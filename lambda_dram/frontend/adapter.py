#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2020 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2020 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

"""NativePort adapters: clock domain crossing and data width conversion."""

from amaranth.hdl import *
from amaranth.utils import exact_log2

from lambda_dram.common import NativePort, cmd_layout, wdata_layout, rdata_layout
from lambda_dram.stream_utils import (StreamFIFO, StreamAsyncFIFO, StrideDownConverter,
                                      StrideUpConverter, connect_stream)

# NativePortCDC ------------------------------------------------------------------------------------

class NativePortCDC(Elaboratable):
    """Cross a NativePort between clock domains (AsyncFIFO per stream)."""
    def __init__(self, port_from, port_to,
                 cmd_depth   = 4,
                 wdata_depth = 16,
                 rdata_depth = 16):
        assert port_from.address_width == port_to.address_width
        assert port_from.data_width    == port_to.data_width
        assert port_from.mode          == port_to.mode
        self.port_from   = port_from
        self.port_to     = port_to
        self.cmd_depth   = cmd_depth
        self.wdata_depth = wdata_depth
        self.rdata_depth = rdata_depth

    def elaborate(self, platform):
        m = Module()
        port_from = self.port_from
        port_to   = self.port_to
        address_width = port_from.address_width
        data_width    = port_from.data_width
        mode          = port_from.mode
        cd_from = port_from.clock_domain
        cd_to   = port_to.clock_domain

        m.submodules.cmd_cdc = cmd_cdc = StreamAsyncFIFO(
            cmd_layout(address_width), self.cmd_depth, w_domain=cd_from, r_domain=cd_to)
        connect_stream(m, port_from.cmd, cmd_cdc.sink)
        connect_stream(m, cmd_cdc.source, port_to.cmd)

        if mode in ["write", "both"]:
            m.submodules.wdata_cdc = wdata_cdc = StreamAsyncFIFO(
                wdata_layout(data_width), self.wdata_depth, w_domain=cd_from, r_domain=cd_to)
            connect_stream(m, port_from.wdata, wdata_cdc.sink)
            connect_stream(m, wdata_cdc.source, port_to.wdata)

        if mode in ["read", "both"]:
            m.submodules.rdata_cdc = rdata_cdc = StreamAsyncFIFO(
                rdata_layout(data_width), self.rdata_depth, w_domain=cd_to, r_domain=cd_from)
            connect_stream(m, port_to.rdata, rdata_cdc.sink)
            connect_stream(m, rdata_cdc.source, port_from.rdata)
        return m

# NativePortDownConverter --------------------------------------------------------------------------

class NativePortDownConverter(Elaboratable):
    """Native port DownConverter

    Reduces the user port data width to fit the controller data width.
    With N = port_from.data_width/port_to.data_width:
    - Address is adapted (multiplied by N + internal increments)
    - A write from the user is split into N writes to the controller.
    - A read from the user generates N reads to the controller; returned data
      is regrouped into a single wide word.
    """
    def __init__(self, port_from, port_to, reverse=False):
        assert port_from.clock_domain == port_to.clock_domain
        assert port_from.data_width    > port_to.data_width
        assert port_from.mode         == port_to.mode
        if port_from.data_width % port_to.data_width:
            raise ValueError("Ratio must be an int")
        self.port_from = port_from
        self.port_to   = port_to
        self.reverse   = reverse

    def elaborate(self, platform):
        m = Module()
        port_from = self.port_from
        port_to   = self.port_to
        ratio     = port_from.data_width//port_to.data_width
        mode      = port_from.mode

        cmd_count = Signal(range(ratio))
        cmd_addr  = Signal(len(port_from.cmd.p.addr))
        cmd_we    = Signal()
        cmd_last  = Signal()

        with m.FSM():
            with m.State("IDLE"):
                m.d.comb += port_from.cmd.ready.eq(1)
                with m.If(port_from.cmd.valid):
                    m.d.sync += [
                        cmd_count.eq(0),
                        cmd_addr.eq(port_from.cmd.p.addr),
                        cmd_we.eq(port_from.cmd.p.we),
                        cmd_last.eq(port_from.cmd.p.last),
                    ]
                    m.next = "CONVERT"
            with m.State("CONVERT"):
                m.d.comb += [
                    port_to.cmd.valid.eq(1),
                    port_to.cmd.p.we.eq(cmd_we),
                    port_to.cmd.p.addr.eq(cmd_addr*ratio + cmd_count),
                    port_to.cmd.p.last.eq(cmd_last & (cmd_count == ratio - 1)),
                ]
                with m.If(port_to.cmd.ready):
                    m.d.sync += cmd_count.eq(cmd_count + 1)
                    with m.If(cmd_count == ratio - 1):
                        m.next = "IDLE"

        if mode in ["write", "both"]:
            m.submodules.wdata_converter = wdata_converter = StrideDownConverter(
                wdata_layout(port_from.data_width), wdata_layout(port_to.data_width),
                reverse=self.reverse)
            connect_stream(m, port_from.wdata, wdata_converter.sink)
            connect_stream(m, wdata_converter.source, port_to.wdata)

        if mode in ["read", "both"]:
            m.submodules.rdata_converter = rdata_converter = StrideUpConverter(
                rdata_layout(port_to.data_width), rdata_layout(port_from.data_width),
                reverse=self.reverse)
            connect_stream(m, port_to.rdata, rdata_converter.sink)
            connect_stream(m, rdata_converter.source, port_from.rdata)
        return m

# NativePortUpConverter ----------------------------------------------------------------------------

class NativePortUpConverter(Elaboratable):
    """Native port UpConverter

    Increases the user port data width to fit the controller data width.
    With N = port_to.data_width/port_from.data_width:
    - Address is adapted (divided by N)
    - N reads from the user are regrouped into a single controller read
      (when possible, i.e. when consecutive and bursting)
    - N writes from the user are regrouped into a single controller write
      (when possible)
    Incomplete writes/reads (n < N) are handled automatically in the middle of
    a burst, but the last command has to use cmd.last=1 if the last burst is
    not complete.
    """
    def __init__(self, port_from, port_to, reverse=False):
        assert port_from.clock_domain == port_to.clock_domain
        assert port_from.data_width    < port_to.data_width
        assert port_from.mode         == port_to.mode
        if port_to.data_width % port_from.data_width:
            raise ValueError("Ratio must be an int")
        self.port_from = port_from
        self.port_to   = port_to
        self.reverse   = reverse

    def elaborate(self, platform):
        m = Module()
        port_from  = self.port_from
        port_to    = self.port_to
        ratio      = port_to.data_width//port_from.data_width
        mode       = port_from.mode
        chunk_bits = exact_log2(ratio)

        # Command ----------------------------------------------------------------------------------

        # Store the subword request order for the current port_to command.
        cmd_count        = Signal(range(ratio + 1))
        cmd_order        = Signal(ratio*chunk_bits)
        cmd_chunks       = Signal(ratio)
        cmd_sel          = Signal(ratio)
        cmd_selected     = Signal()
        cmd_buffer_layout = {"we": 1, "count": len(cmd_count), "order": len(cmd_order)}
        m.submodules.cmd_buffer = cmd_buffer = StreamFIFO(cmd_buffer_layout, 0)
        # Store last received command.
        cmd_addr         = Signal.like(port_from.cmd.p.addr)
        cmd_we           = Signal()
        cmd_last         = Signal()
        # Indicates that we need to proceed to the next port_to command.
        next_cmd         = Signal()
        addr_changed     = Signal()
        # Signals that indicate that write/read conversion has finished.
        wdata_finished   = Signal()
        rdata_finished   = Signal()
        # Used to prevent reading an old value if the previous command wrote the same address.
        read_lock        = Signal()
        read_unlocked    = Signal()
        rw_collision     = Signal()

        # Different order depending on read/write:
        # - read:  new -> cmd -> fill -> commit -> new
        # - write: new -> fill -> commit -> cmd -> new
        # For writes we have to send the command at the end to prevent situations when, during
        # a burst, the controller expects data (wdata_ready=1) but the write converter is still
        # converting.
        with m.FSM():
            with m.State("NEW"):
                m.d.comb += port_from.cmd.ready.eq(port_from.cmd.valid & ~read_lock)
                with m.If(port_from.cmd.ready):
                    m.d.sync += [
                        cmd_addr.eq(port_from.cmd.p.addr),
                        cmd_we.eq(port_from.cmd.p.we),
                        cmd_last.eq(port_from.cmd.p.last),
                        cmd_count.eq(1),
                        cmd_order[:chunk_bits].eq(port_from.cmd.p.addr[:chunk_bits]),
                        cmd_chunks.eq(cmd_sel),
                    ]
                    with m.If(port_from.cmd.p.we):
                        m.next = "FILL"
                    with m.Else():
                        m.next = "CMD"
            with m.State("CMD"):
                m.d.comb += [
                    port_to.cmd.valid.eq(1),
                    port_to.cmd.p.we.eq(cmd_we),
                    port_to.cmd.p.addr.eq(cmd_addr[chunk_bits:]),
                    port_to.cmd.p.last.eq(cmd_last),
                ]
                with m.If(port_to.cmd.ready):
                    with m.If(cmd_we):
                        m.next = "NEW"
                    with m.Else():
                        m.next = "FILL"
            with m.State("FILL"):
                with m.If(next_cmd):
                    m.next = "COMMIT"
                with m.Else():  # Acknowledge incoming commands, while filling the request order.
                    m.d.comb += port_from.cmd.ready.eq(port_from.cmd.valid)
                    m.d.sync += cmd_last.eq(port_from.cmd.p.last)
                    with m.If(port_from.cmd.valid):
                        m.d.sync += [
                            cmd_count.eq(cmd_count + 1),
                            cmd_chunks.eq(cmd_chunks | cmd_sel),
                        ]
                        with m.Switch(cmd_count):
                            for i in range(ratio):
                                with m.Case(i):
                                    m.d.sync += cmd_order[i*chunk_bits:(i+1)*chunk_bits].eq(
                                        port_from.cmd.p.addr[:chunk_bits])
            with m.State("COMMIT"):
                m.d.comb += [
                    cmd_buffer.sink.valid.eq(1),
                    cmd_buffer.sink.p.we.eq(cmd_we),
                    cmd_buffer.sink.p.count.eq(cmd_count),
                    cmd_buffer.sink.p.order.eq(cmd_order),
                ]
                with m.If(cmd_buffer.sink.ready):
                    with m.If(cmd_we):
                        m.next = "CMD"
                    with m.Else():
                        m.next = "NEW"

        m.d.comb += [
            cmd_sel.eq(1 << port_from.cmd.p.addr[:chunk_bits]),
            cmd_selected.eq((cmd_chunks & cmd_sel) != 0),
            cmd_buffer.source.ready.eq(wdata_finished | rdata_finished),
            addr_changed.eq(cmd_addr[chunk_bits:] != port_from.cmd.p.addr[chunk_bits:]),
            # Collision happens on a write-to-read transition when the address does not change.
            rw_collision.eq(cmd_we & (port_from.cmd.valid & ~port_from.cmd.p.we) & ~addr_changed),
            # Go to the next command if one of the following happens:
            #  - port_to address changes.
            #  - cmd type changes.
            #  - the requested chunk has already been selected.
            #  - we received all the `ratio` commands.
            #  - this is the last command in a sequence.
            #  - master requests a flush.
            next_cmd.eq(addr_changed | (cmd_we != port_from.cmd.p.we)
                        | (port_from.cmd.valid & cmd_selected)
                        | (cmd_count == ratio) | cmd_last | port_from.flush),
        ]

        # Block sending a read command if we have just written to that address.
        with m.If(wdata_finished):
            m.d.sync += [
                read_lock.eq(0),
                read_unlocked.eq(1),
            ]
        with m.Elif(rw_collision & ~port_to.cmd.valid & ~read_unlocked):
            m.d.sync += read_lock.eq(1)
        with m.If(port_from.cmd.valid & port_from.cmd.ready):
            m.d.sync += read_unlocked.eq(0)

        # Read Datapath ----------------------------------------------------------------------------

        if mode in ["read", "both"]:
            # Queue received data not to lose it when it comes too fast.
            m.submodules.rdata_fifo = rdata_fifo = StreamFIFO(
                rdata_layout(port_to.data_width), ratio - 1)

            rdata_count = Signal(range(ratio))
            rdata_chunk = Signal(chunk_bits)
            rdata_valid = Signal()

            connect_stream(m, port_to.rdata, rdata_fifo.sink)

            with m.Switch(rdata_count):
                for i in range(ratio):
                    with m.Case(i):
                        m.d.comb += rdata_chunk.eq(
                            cmd_buffer.source.p.order[i*chunk_bits:(i+1)*chunk_bits])
            with m.Switch(rdata_chunk):
                for i in range(ratio):
                    n = ratio - 1 - i if self.reverse else i
                    with m.Case(i):
                        m.d.comb += port_from.rdata.p.data.eq(
                            rdata_fifo.source.p.data[
                                n*port_from.data_width:(n+1)*port_from.data_width])

            m.d.comb += [
                rdata_valid.eq(cmd_buffer.source.valid & ~cmd_buffer.source.p.we
                               & rdata_fifo.source.valid),
                port_from.rdata.valid.eq(rdata_valid),
                rdata_fifo.source.ready.eq(rdata_finished),
                rdata_finished.eq(rdata_valid & port_from.rdata.ready
                                  & (rdata_count == (cmd_buffer.source.p.count - 1))),
            ]
            with m.If(rdata_finished):
                m.d.sync += rdata_count.eq(0)
            with m.Elif(rdata_valid & port_from.rdata.ready):
                m.d.sync += rdata_count.eq(rdata_count + 1)

        # Write Datapath ---------------------------------------------------------------------------

        if mode in ["write", "both"]:
            # Queue write data not to miss it when the lower chunks haven't been requested.
            m.submodules.wdata_fifo = wdata_fifo = StreamFIFO(
                wdata_layout(port_from.data_width), ratio - 1)
            m.submodules.wdata_buffer = wdata_buffer = StreamFIFO(
                wdata_layout(port_to.data_width), 1)

            wdata_count   = Signal(range(ratio))
            wdata_chunk   = Signal(chunk_bits)
            wdata_data    = Signal(port_to.data_width)
            wdata_we      = Signal(port_to.data_width//8)
            wdata_pending = Signal()
            wdata_accept  = Signal()
            wdata_last    = Signal()

            connect_stream(m, port_from.wdata, wdata_fifo.sink)
            connect_stream(m, wdata_buffer.source, port_to.wdata)

            with m.Switch(wdata_count):
                for i in range(ratio):
                    with m.Case(i):
                        m.d.comb += wdata_chunk.eq(
                            cmd_buffer.source.p.order[i*chunk_bits:(i+1)*chunk_bits])

            m.d.comb += [
                wdata_buffer.sink.valid.eq(wdata_pending),
                wdata_buffer.sink.p.data.eq(wdata_data),
                wdata_buffer.sink.p.we.eq(wdata_we),
                wdata_fifo.source.ready.eq(cmd_buffer.source.valid & cmd_buffer.source.p.we
                                           & ~wdata_pending),
                wdata_accept.eq(wdata_fifo.source.valid & wdata_fifo.source.ready),
                wdata_last.eq(wdata_count == (cmd_buffer.source.p.count - 1)),
                wdata_finished.eq(wdata_buffer.sink.valid & wdata_buffer.sink.ready),
            ]

            we_width = port_from.data_width//8
            with m.If(wdata_finished):
                m.d.sync += [
                    wdata_count.eq(0),
                    wdata_data.eq(0),
                    wdata_we.eq(0),
                    wdata_pending.eq(0),
                ]
            with m.Elif(wdata_accept):
                with m.Switch(wdata_chunk):
                    for i in range(ratio):
                        n = ratio - 1 - i if self.reverse else i
                        with m.Case(i):
                            m.d.sync += [
                                wdata_data[n*port_from.data_width:(n+1)*port_from.data_width].eq(
                                    wdata_fifo.source.p.data),
                                wdata_we[n*we_width:(n+1)*we_width].eq(
                                    wdata_fifo.source.p.we),
                            ]
                with m.If(wdata_last):
                    m.d.sync += wdata_pending.eq(1)
                with m.Else():
                    m.d.sync += wdata_count.eq(wdata_count + 1)
        return m

# NativePortConverter ------------------------------------------------------------------------------

class NativePortConverter(Elaboratable):
    def __init__(self, port_from, port_to, reverse=False):
        assert port_from.clock_domain == port_to.clock_domain
        assert port_from.mode         == port_to.mode
        self.port_from = port_from
        self.port_to   = port_to
        self.reverse   = reverse

    def elaborate(self, platform):
        m = Module()
        port_from = self.port_from
        port_to   = self.port_to
        ratio = port_from.data_width/port_to.data_width
        if ratio > 1:
            m.submodules.converter = NativePortDownConverter(port_from, port_to, self.reverse)
        elif ratio < 1:
            m.submodules.converter = NativePortUpConverter(port_from, port_to, self.reverse)
        else:
            m.d.comb += port_from.connect(port_to)
        return m
