#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""BankMachine (Rows/Columns management)."""

import math

from amaranth.hdl import *
from amaranth.lib.fifo import SyncFIFO, SyncFIFOBuffered
from amaranth.utils import exact_log2

from lambda_dram.common import BankPort, CommandRequestRW, tXXDController

# AddressSlicer ------------------------------------------------------------------------------------

class _AddressSlicer:
    """Helper for extracting row/col from address

    Column occupies lower bits of the address, row - higher bits. Address has
    a forced alignment, so column does not contain alignment bits.
    """
    def __init__(self, colbits, address_align):
        self.colbits       = colbits
        self.address_align = address_align

    def row(self, address):
        split = self.colbits - self.address_align
        return address[split:]

    def col(self, address):
        split = self.colbits - self.address_align
        if self.colbits > 10:
            # A10 is reserved for auto-precharge, this bit needs to be skipped for col addresses.
            return Cat(
                Const(0, self.address_align),
                address[:10-self.address_align],
                Const(0, 1),
                address[10-self.address_align:split],
            )
        else:
            return Cat(
                Const(0, self.address_align),
                address[:split],
            )

# BankMachine --------------------------------------------------------------------------------------

class BankMachine(Elaboratable):
    """Converts requests from ports into DRAM commands

    BankMachine abstracts a single DRAM bank by keeping track of the currently
    selected row. It converts requests from the Crossbar targetted to that bank
    into DRAM commands that go to the Multiplexer, inserting any needed
    activate/precharge commands (with optional auto-precharge). It also keeps
    track of and enforces some DRAM timings (other timings are enforced in the
    Multiplexer).

    BankMachines work independently from the data path (which connects the
    Crossbar with the Multiplexer directly).

    The stream of requests from the Crossbar is queued, so that the requests
    can be "looked ahead", and auto-precharge can be performed (if enabled in
    settings).

    Lock (BankPort.lock) is used to synchronise with the Crossbar. It is held
    when:
     - there is a valid command awaiting in ``cmd_buffer_lookahead`` - this
       buffer becomes ready simply when the next data gets fetched to
       ``cmd_buffer``
     - there is a valid command in ``cmd_buffer`` - ``cmd_buffer`` becomes
       ready when the BankMachine sends wdata_ready/rdata_valid back to the
       crossbar
    """
    def __init__(self, n, address_width, address_align, nranks, settings):
        self.n             = n
        self.address_width = address_width
        self.address_align = address_align
        self.nranks        = nranks
        self.settings      = settings

        self.req = BankPort(address_width, name=f"bank{n}_req")
        self.refresh_req = Signal(name=f"bank{n}_refresh_req")
        self.refresh_gnt = Signal(name=f"bank{n}_refresh_gnt")

        a  = settings.geom.addressbits
        ba = settings.geom.bankbits + exact_log2(nranks)
        self.cmd = CommandRequestRW(a, ba, name=f"bank{n}_cmd")

    def elaborate(self, platform):
        m = Module()
        settings = self.settings
        req      = self.req
        cmd      = self.cmd

        auto_precharge = Signal()

        # Command buffer ---------------------------------------------------------------------------
        # Lookahead FIFO followed by a 1-deep output buffer (to detect row change).
        fifo_width = 1 + len(req.addr)  # {we, addr}
        fifo_cls = SyncFIFOBuffered if settings.cmd_buffer_buffered else SyncFIFO
        m.submodules.cmd_buffer_lookahead = lookahead = fifo_cls(
            width=fifo_width, depth=settings.cmd_buffer_depth)

        # Lookahead source fields.
        la_valid = Signal()
        la_we    = Signal()
        la_addr  = Signal(len(req.addr))
        m.d.comb += [
            la_valid.eq(lookahead.r_rdy),
            la_we.eq(lookahead.r_data[0]),
            la_addr.eq(lookahead.r_data[1:]),
        ]

        # Output buffer (LiteX stream.Buffer equivalent).
        buf_valid = Signal()
        buf_we    = Signal()
        buf_addr  = Signal(len(req.addr))
        buf_ready = Signal()  # driven below: entry consumed on data transfer
        buf_sink_ready = Signal()
        m.d.comb += buf_sink_ready.eq(~buf_valid | buf_ready)
        with m.If(la_valid & buf_sink_ready):
            m.d.sync += [
                buf_valid.eq(1),
                buf_we.eq(la_we),
                buf_addr.eq(la_addr),
            ]
        with m.Elif(buf_ready):
            m.d.sync += buf_valid.eq(0)

        m.d.comb += [
            # req -> lookahead FIFO
            lookahead.w_data.eq(Cat(req.we, req.addr)),
            lookahead.w_en.eq(req.valid),
            req.ready.eq(lookahead.w_rdy),
            # lookahead -> buffer
            lookahead.r_en.eq(buf_sink_ready),
            # buffer consumed when data transferred
            buf_ready.eq(req.wdata_ready | req.rdata_valid),
            # lock while any command pending
            req.lock.eq(la_valid | buf_valid),
        ]

        slicer = _AddressSlicer(settings.geom.colbits, self.address_align)

        # Row tracking -----------------------------------------------------------------------------
        row        = Signal(settings.geom.rowbits)
        row_opened = Signal()
        row_hit    = Signal()
        row_open   = Signal()
        row_close  = Signal()
        m.d.comb += row_hit.eq(row == slicer.row(buf_addr))
        with m.If(row_close):
            m.d.sync += row_opened.eq(0)
        with m.Elif(row_open):
            m.d.sync += [
                row_opened.eq(1),
                row.eq(slicer.row(buf_addr)),
            ]

        # Address generation -----------------------------------------------------------------------
        row_col_n_addr_sel = Signal()
        m.d.comb += cmd.ba.eq(self.n)
        with m.If(row_col_n_addr_sel):
            m.d.comb += cmd.a.eq(slicer.row(buf_addr))
        with m.Else():
            m.d.comb += cmd.a.eq((auto_precharge << 10) | slicer.col(buf_addr))

        # tWTP (write-to-precharge) controller -----------------------------------------------------
        write_latency = math.ceil(settings.phy.cwl / settings.phy.nphases)
        precharge_time = write_latency + settings.timing.tWR + settings.timing.tCCD  # AL=0
        m.submodules.twtpcon = twtpcon = tXXDController(precharge_time)
        m.d.comb += twtpcon.valid.eq(cmd.valid & cmd.ready & cmd.is_write)

        # tRC (activate-activate) controller -------------------------------------------------------
        m.submodules.trccon = trccon = tXXDController(settings.timing.tRC)
        m.d.comb += trccon.valid.eq(cmd.valid & cmd.ready & row_open)

        # tRAS (activate-precharge) controller -----------------------------------------------------
        m.submodules.trascon = trascon = tXXDController(settings.timing.tRAS)
        m.d.comb += trascon.valid.eq(cmd.valid & cmd.ready & row_open)

        # Auto Precharge generation ----------------------------------------------------------------
        # Generate auto precharge when current and next cmds are to different rows.
        if settings.with_auto_precharge:
            with m.If(la_valid & buf_valid):
                with m.If(slicer.row(la_addr) != slicer.row(buf_addr)):
                    m.d.comb += auto_precharge.eq(row_close == 0)

        # Control and command generation FSM -------------------------------------------------------
        # Note: tRRD, tFAW, tCCD, tWTR timings are enforced by the Multiplexer.
        trp_cycles  = max(settings.timing.tRP - 1, 1)
        trcd_cycles = max(settings.timing.tRCD - 1, 1)
        trp_count   = Signal(range(max(trp_cycles, 2)))
        trcd_count  = Signal(range(max(trcd_cycles, 2)))

        with m.FSM() as fsm:
            with m.State("REGULAR"):
                with m.If(self.refresh_req):
                    m.next = "REFRESH"
                with m.Elif(buf_valid):
                    with m.If(row_opened):
                        with m.If(row_hit):
                            m.d.comb += cmd.valid.eq(1)
                            with m.If(buf_we):
                                m.d.comb += [
                                    req.wdata_ready.eq(cmd.ready),
                                    cmd.is_write.eq(1),
                                    cmd.we.eq(1),
                                ]
                            with m.Else():
                                m.d.comb += [
                                    req.rdata_valid.eq(cmd.ready),
                                    cmd.is_read.eq(1),
                                ]
                            m.d.comb += cmd.cas.eq(1)
                            with m.If(cmd.ready & auto_precharge):
                                m.next = "AUTOPRECHARGE"
                        with m.Else():  # row_opened & ~row_hit
                            m.next = "PRECHARGE"
                    with m.Else():  # ~row_opened
                        m.next = "ACTIVATE"
            with m.State("PRECHARGE"):
                # Note: we are presenting the column address, A10 is always low.
                with m.If(twtpcon.ready & trascon.ready):
                    m.d.comb += cmd.valid.eq(1)
                    with m.If(cmd.ready):
                        m.d.sync += trp_count.eq(trp_cycles - 1)
                        m.next = "TRP"
                    m.d.comb += [
                        cmd.ras.eq(1),
                        cmd.we.eq(1),
                        cmd.is_cmd.eq(1),
                    ]
                m.d.comb += row_close.eq(1)
            with m.State("AUTOPRECHARGE"):
                with m.If(twtpcon.ready & trascon.ready):
                    m.d.sync += trp_count.eq(trp_cycles - 1)
                    m.next = "TRP"
                m.d.comb += row_close.eq(1)
            with m.State("TRP"):
                with m.If(trp_count == 0):
                    m.next = "ACTIVATE"
                with m.Else():
                    m.d.sync += trp_count.eq(trp_count - 1)
            with m.State("ACTIVATE"):
                with m.If(trccon.ready):
                    m.d.comb += [
                        row_col_n_addr_sel.eq(1),
                        row_open.eq(1),
                        cmd.valid.eq(1),
                        cmd.is_cmd.eq(1),
                    ]
                    with m.If(cmd.ready):
                        m.d.sync += trcd_count.eq(trcd_cycles - 1)
                        m.next = "TRCD"
                    m.d.comb += cmd.ras.eq(1)
            with m.State("TRCD"):
                with m.If(trcd_count == 0):
                    m.next = "REGULAR"
                with m.Else():
                    m.d.sync += trcd_count.eq(trcd_count - 1)
            with m.State("REFRESH"):
                with m.If(twtpcon.ready):
                    m.d.comb += self.refresh_gnt.eq(1)
                m.d.comb += [
                    row_close.eq(1),
                    cmd.is_cmd.eq(1),
                ]
                with m.If(~self.refresh_req):
                    m.next = "REGULAR"
        return m
