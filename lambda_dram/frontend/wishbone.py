#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2024 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Wishbone frontend: bridges an amaranth-soc Wishbone bus to a NativePort."""

from amaranth.hdl import *
from amaranth.utils import exact_log2

CTI_BURST_INCREMENTING = 0b010


class Wishbone2Native(Elaboratable):
    """Bridge a Wishbone bus (amaranth_soc.wishbone.Interface) to a NativePort.

    The Wishbone data width must be equal to or narrower than the native port
    data width. When narrower:

    - If the bus has the ``cti`` feature, incrementing bursts are merged: write
      beats targeting the same native word share a single native write (byte
      enables select the lanes), and a native read is cached so subsequent
      lanes of the burst are served without further DRAM accesses.
    - Otherwise each Wishbone beat performs one native-port transaction.

    Wishbone addressing is in Wishbone words (the amaranth-soc convention).

    Parameters
    ----------
    wishbone : amaranth_soc.wishbone.Interface
        Wishbone bus (slave side, driven by an external master).
    port : NativePort
        Native port obtained from ``Crossbar.get_port()``.
    base_address : int
        Base address of the DRAM in the Wishbone address space (in bytes).
    """
    def __init__(self, wishbone, port, base_address=0x00000000):
        self.wishbone     = wishbone
        self.port         = port
        self.base_address = base_address

        wishbone_data_width = len(wishbone.dat_w)
        port_data_width     = len(port.wdata.p.data)
        if wishbone_data_width > port_data_width:
            raise NotImplementedError(
                f"Wishbone data width ({wishbone_data_width}) > port data width "
                f"({port_data_width}); downconversion not implemented yet")
        if port_data_width % wishbone_data_width != 0:
            raise ValueError("Port data width must be a multiple of the Wishbone data width")
        self.ratio = port_data_width // wishbone_data_width

    def elaborate(self, platform):
        if self.ratio > 1 and hasattr(self.wishbone, "cti"):
            return self.elaborate_burst_upconverter()
        return self.elaborate_simple()

    def elaborate_simple(self):
        m = Module()
        wishbone = self.wishbone
        port     = self.port
        ratio    = self.ratio

        wb_data_width = len(wishbone.dat_w)
        wb_sel_width  = len(wishbone.sel)

        aborted = Signal()
        offset  = self.base_address >> exact_log2(wb_data_width//8)

        # Address split: lower bits select the lane inside the native word.
        narrow_addr = Signal(len(wishbone.adr))
        m.d.comb += narrow_addr.eq(wishbone.adr - offset)
        if ratio > 1:
            ratio_bits = exact_log2(ratio)
            chunk = narrow_addr[:ratio_bits]
            m.d.comb += port.cmd.p.addr.eq(narrow_addr[ratio_bits:])
        else:
            chunk = Const(0)
            m.d.comb += port.cmd.p.addr.eq(narrow_addr)

        # Lane placement for writes, lane selection for reads.
        wdata_shifted = Signal(len(port.wdata.p.data))
        wsel_shifted  = Signal(len(port.wdata.p.we))
        rdata_lane    = Signal(wb_data_width)
        chunk_r       = Signal.like(chunk)
        with m.Switch(chunk):
            for i in range(ratio):
                with m.Case(i):
                    m.d.comb += [
                        wdata_shifted[i*wb_data_width:(i+1)*wb_data_width].eq(wishbone.dat_w),
                        wsel_shifted[i*wb_sel_width:(i+1)*wb_sel_width].eq(wishbone.sel),
                    ]
        with m.Switch(chunk_r):
            for i in range(ratio):
                with m.Case(i):
                    m.d.comb += rdata_lane.eq(
                        port.rdata.p.data[i*wb_data_width:(i+1)*wb_data_width])

        m.d.comb += [
            port.cmd.p.we.eq(wishbone.we),
            # Always wait for reads (needed e.g. by NativePortUpConverter to commit
            # a read immediately instead of waiting for more burst beats); writes may
            # still be grouped downstream and are flushed when the cycle ends.
            port.cmd.p.last.eq(~wishbone.we),
            port.flush.eq(~wishbone.cyc),  # Flush writes when transaction ends.
            port.rdata.ready.eq(1),
        ]

        with m.FSM() as fsm:
            with m.State("CMD"):
                m.d.comb += port.cmd.valid.eq(wishbone.cyc & wishbone.stb)
                with m.If(port.cmd.valid & port.cmd.ready):
                    m.d.sync += chunk_r.eq(chunk)
                    with m.If(wishbone.we):
                        m.next = "WRITE"
                    with m.Else():
                        m.next = "READ"
                m.d.sync += aborted.eq(0)
            with m.State("WRITE"):
                m.d.comb += [
                    port.wdata.valid.eq(wishbone.stb & wishbone.we),
                    port.wdata.p.data.eq(wdata_shifted),
                    port.wdata.p.we.eq(wsel_shifted),
                ]
                m.d.sync += aborted.eq(~wishbone.cyc | aborted)
                with m.If(port.wdata.valid & port.wdata.ready):
                    m.d.comb += wishbone.ack.eq(wishbone.cyc & ~aborted)
                    m.next = "CMD"
            with m.State("READ"):
                m.d.sync += aborted.eq(~wishbone.cyc | aborted)
                with m.If(port.rdata.valid):
                    m.d.comb += [
                        wishbone.ack.eq(wishbone.cyc & ~aborted),
                        wishbone.dat_r.eq(rdata_lane),
                    ]
                    m.next = "CMD"
        return m

    def elaborate_burst_upconverter(self):
        """Narrow Wishbone with CTI: merge incrementing-burst beats per native word
        (port of LiteDRAM's burst upconverter)."""
        m = Module()
        wishbone = self.wishbone
        port     = self.port
        ratio    = self.ratio

        wb_data_width  = len(wishbone.dat_w)
        wb_sel_width   = len(wishbone.sel)
        port_dw        = len(port.wdata.p.data)
        port_sel_width = port_dw//8
        ratio_bits     = exact_log2(ratio)
        offset         = self.base_address >> exact_log2(wb_data_width//8)

        # Wishbone remains word-addressed at the narrow width. The upper bits select
        # the native word; the lower bits select the lane inside it.
        narrow_addr   = Signal(len(wishbone.adr))
        wide_addr     = Signal(len(port.cmd.p.addr))
        chunk         = Signal(ratio_bits)
        chunk_bit     = Signal(ratio)
        wishbone_last = Signal()
        m.d.comb += [
            narrow_addr.eq(wishbone.adr - offset),
            wide_addr.eq(narrow_addr[ratio_bits:]),
            chunk.eq(narrow_addr[:ratio_bits]),
            wishbone_last.eq(wishbone.cti != CTI_BURST_INCREMENTING),
            port.flush.eq(~wishbone.cyc),
            port.rdata.ready.eq(1),
        ]
        # One-hot version of the selected lane, used by the write merge logic.
        with m.Switch(chunk):
            for i in range(ratio):
                with m.Case(i):
                    m.d.comb += chunk_bit.eq(1 << i)

        # Write path ---------------------------------------------------------------------------
        wr_valid      = Signal()
        wr_addr       = Signal.like(port.cmd.p.addr)
        wr_data       = Signal(port_dw)
        wr_we         = Signal(port_sel_width)
        wr_sel        = Signal(ratio)
        wr_last       = Signal()
        wr_can_merge  = Signal()
        wr_next_sel   = Signal(ratio)
        wr_flush      = Signal()
        wr_chunk_data = Signal(port_dw)
        wr_chunk_we   = Signal(port_sel_width)

        with m.Switch(chunk):
            for i in range(ratio):
                with m.Case(i):
                    # Place the current beat and byte enables in their native lane.
                    m.d.comb += [
                        wr_chunk_data[i*wb_data_width:(i+1)*wb_data_width].eq(wishbone.dat_w),
                        wr_chunk_we[i*wb_sel_width:(i+1)*wb_sel_width].eq(wishbone.sel),
                    ]
        m.d.comb += [
            # Merge only when the next beat targets the same native word and a free lane.
            wr_can_merge.eq(~wr_valid | ((wr_addr == wide_addr) & ((wr_sel & chunk_bit) == 0))),
            wr_next_sel.eq(wr_sel | chunk_bit),
            wr_flush.eq(wishbone_last | (wr_next_sel == 2**ratio - 1)),
        ]

        # Read path ----------------------------------------------------------------------------
        rd_cache_valid = Signal()
        rd_cache_addr  = Signal.like(port.cmd.p.addr)
        rd_cache_data  = Signal(port_dw)
        rd_addr        = Signal.like(port.cmd.p.addr)
        rd_chunk       = Signal(ratio_bits)
        rd_last        = Signal()
        rd_cache_hit   = Signal()
        rd_cache_rdata = Signal(wb_data_width)
        rd_port_rdata  = Signal(wb_data_width)
        aborted        = Signal()

        m.d.comb += rd_cache_hit.eq(rd_cache_valid & (rd_cache_addr == wide_addr))
        with m.Switch(chunk):
            for i in range(ratio):
                with m.Case(i):
                    m.d.comb += rd_cache_rdata.eq(
                        rd_cache_data[i*wb_data_width:(i+1)*wb_data_width])
        with m.Switch(rd_chunk):
            for i in range(ratio):
                with m.Case(i):
                    m.d.comb += rd_port_rdata.eq(
                        port.rdata.p.data[i*wb_data_width:(i+1)*wb_data_width])

        with m.FSM():
            with m.State("CMD"):
                m.d.sync += aborted.eq(0)
                with m.If(~wishbone.cyc):
                    m.d.sync += rd_cache_valid.eq(0)
                    with m.If(wr_valid):
                        # Wishbone ended with a partial native word pending; write it now.
                        m.d.sync += wr_last.eq(1)
                        m.next = "WRITE-CMD"
                with m.Elif(wishbone.stb):
                    with m.If(wishbone.we):
                        m.d.sync += rd_cache_valid.eq(0)
                        with m.If(wr_can_merge):
                            m.d.comb += wishbone.ack.eq(1)
                            m.d.sync += [
                                wr_valid.eq(1),
                                wr_addr.eq(Mux(wr_valid, wr_addr, wide_addr)),
                                wr_data.eq(Mux(wr_valid, wr_data | wr_chunk_data,
                                               wr_chunk_data)),
                                wr_we.eq(Mux(wr_valid, wr_we | wr_chunk_we, wr_chunk_we)),
                                wr_sel.eq(wr_next_sel),
                                wr_last.eq(wishbone_last),
                            ]
                            with m.If(wr_flush):
                                m.next = "WRITE-CMD"
                        with m.Else():
                            m.d.sync += wr_last.eq(1)
                            m.next = "WRITE-CMD"
                    with m.Else():
                        with m.If(wr_valid):
                            # Preserve write/read ordering by draining pending writes first.
                            m.d.sync += wr_last.eq(1)
                            m.next = "WRITE-CMD"
                        with m.Elif(rd_cache_hit):
                            # A previous native read already fetched this lane.
                            m.d.comb += [
                                wishbone.ack.eq(1),
                                wishbone.dat_r.eq(rd_cache_rdata),
                            ]
                            with m.If(wishbone_last):
                                m.d.sync += rd_cache_valid.eq(0)
                        with m.Else():
                            m.d.sync += [
                                rd_addr.eq(wide_addr),
                                rd_chunk.eq(chunk),
                                rd_last.eq(wishbone_last),
                            ]
                            m.next = "READ-CMD"
            with m.State("WRITE-CMD"):
                with m.If(wr_valid):
                    m.d.comb += [
                        port.cmd.valid.eq(1),
                        port.cmd.p.we.eq(1),
                        port.cmd.p.addr.eq(wr_addr),
                        port.cmd.p.last.eq(wr_last),
                    ]
                    with m.If(port.cmd.ready):
                        m.next = "WRITE-DATA"
                with m.Else():
                    m.next = "CMD"
            with m.State("WRITE-DATA"):
                m.d.comb += [
                    port.wdata.valid.eq(1),
                    port.wdata.p.data.eq(wr_data),
                    port.wdata.p.we.eq(wr_we),
                ]
                with m.If(port.wdata.ready):
                    m.d.sync += [
                        wr_valid.eq(0),
                        wr_data.eq(0),
                        wr_we.eq(0),
                        wr_sel.eq(0),
                    ]
                    m.next = "CMD"
            with m.State("READ-CMD"):
                with m.If(~wishbone.cyc):
                    m.next = "CMD"
                with m.Else():
                    m.d.comb += [
                        port.cmd.valid.eq(1),
                        port.cmd.p.we.eq(0),
                        port.cmd.p.addr.eq(rd_addr),
                        port.cmd.p.last.eq(rd_last),
                    ]
                    with m.If(port.cmd.ready):
                        m.next = "READ-DATA"
            with m.State("READ-DATA"):
                m.d.sync += aborted.eq(~wishbone.cyc | aborted)
                with m.If(port.rdata.valid):
                    m.d.sync += [
                        rd_cache_data.eq(port.rdata.p.data),
                        rd_cache_addr.eq(rd_addr),
                    ]
                    with m.If(wishbone.cyc & ~aborted):
                        m.d.comb += [
                            wishbone.ack.eq(1),
                            wishbone.dat_r.eq(rd_port_rdata),
                        ]
                        m.d.sync += rd_cache_valid.eq(~rd_last)
                    with m.Else():
                        m.d.sync += rd_cache_valid.eq(0)
                    m.next = "CMD"
        return m
