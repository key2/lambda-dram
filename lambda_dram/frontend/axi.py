#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2018-2022 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""AXI4 frontend: converts an AXI4 slave port (amaranth_soc.axi.AXI4Interface) to a NativePort.

Features:
- Write/Read arbitration.
- Write/Read data buffers (configurable depth).
- Burst support (FIXED/INCR/WRAP).
- ID support.

Limitations:
- Response always OKAY.
- No reordering.
- AXI data width must equal the native port data width.
"""

from amaranth.hdl import *
from amaranth.lib import data
from amaranth.utils import exact_log2

from lambda_dram.core.multiplexer import RoundRobin
from lambda_dram.stream_utils import StreamFIFO, StreamBuffer, make_stream, connect_stream

BURST_FIXED = 0b00
BURST_INCR  = 0b01
BURST_WRAP  = 0b10

RESP_OKAY   = 0b00


def ax_layout(addr_width, id_width):
    return data.StructLayout({
        "addr":  addr_width,
        "id":    max(id_width, 1),
        "len":   8,
        "size":  3,
        "burst": 2,
    })


class AXIBurst2Beat(Elaboratable):
    """Expands an AXI burst descriptor stream into a beat stream.

    ``ax_burst`` and ``ax_beat`` are streams with an ``ax_layout`` payload;
    the beat stream additionally provides ``first``/``last`` markers.
    """
    def __init__(self, ax_burst, ax_beat, capabilities={BURST_FIXED, BURST_INCR, BURST_WRAP}):
        assert BURST_FIXED in capabilities
        self.ax_burst     = ax_burst
        self.ax_beat      = ax_beat
        self.capabilities = capabilities
        self.first = Signal()
        self.last  = Signal()

    def elaborate(self, platform):
        m = Module()
        ax_burst = self.ax_burst
        ax_beat  = self.ax_beat
        capabilities = self.capabilities

        beat_count  = Signal(8)
        beat_size   = Signal(8 + 4)
        beat_offset = Signal(signed(8 + 4 + 1))
        beat_wrap   = Signal(8 + 4)

        m.d.comb += [
            beat_size.eq(1 << ax_burst.p.size),
            beat_wrap.eq(ax_burst.p.len << ax_burst.p.size),
        ]

        m.d.comb += [
            ax_beat.valid.eq(ax_burst.valid | ~self.first),
            self.first.eq(beat_count == 0),
            self.last.eq(beat_count == ax_burst.p.len),
            ax_beat.p.addr.eq(ax_burst.p.addr + beat_offset),
            ax_beat.p.id.eq(ax_burst.p.id),
            ax_beat.p.len.eq(ax_burst.p.len),
            ax_beat.p.size.eq(ax_burst.p.size),
            ax_beat.p.burst.eq(ax_burst.p.burst),
        ]
        with m.If(ax_beat.ready):
            with m.If(self.last):
                m.d.comb += ax_burst.ready.eq(1)

        with m.If(ax_beat.valid & ax_beat.ready):
            with m.If(self.last):
                m.d.sync += [
                    beat_count.eq(0),
                    beat_offset.eq(0),
                ]
            with m.Else():
                m.d.sync += beat_count.eq(beat_count + 1)
                incr = (ax_burst.p.burst == BURST_INCR) & (BURST_INCR in capabilities)
                wrap = (ax_burst.p.burst == BURST_WRAP) & (BURST_WRAP in capabilities)
                with m.If(incr | wrap):
                    m.d.sync += beat_offset.eq(beat_offset + beat_size)
            if BURST_WRAP in capabilities:
                with m.If(ax_burst.p.burst == BURST_WRAP):
                    with m.If((ax_beat.p.addr & beat_wrap) == beat_wrap):
                        m.d.sync += beat_offset.eq(beat_offset - beat_wrap)
        return m


class AXI2NativeW(Elaboratable):
    def __init__(self, axi, port, buffer_depth, base_address):
        assert axi.data_width == port.data_width
        self.axi          = axi
        self.port         = port
        self.buffer_depth = buffer_depth
        self.base_address = base_address
        self.cmd_request  = Signal()
        self.cmd_grant    = Signal()
        # Command outputs, muxed onto port.cmd by AXI2Native (single driver).
        self.cmd_addr  = Signal(len(port.cmd.p.addr))
        self.cmd_last  = Signal()
        self.cmd_ready = Signal()  # driven by AXI2Native
        self.cmd_valid = Signal()

    def elaborate(self, platform):
        m = Module()
        axi  = self.axi
        port = self.port
        buffer_depth = self.buffer_depth
        id_width = max(axi.id_width, 1)

        ashift = exact_log2(port.data_width//8)

        # Burst to Beat ----------------------------------------------------------------------------
        axl = ax_layout(axi.addr_width, axi.id_width)
        m.submodules.aw_buffer = aw_buffer = StreamBuffer(axl)
        m.d.comb += [
            aw_buffer.sink.valid.eq(axi.awvalid),
            axi.awready.eq(aw_buffer.sink.ready),
            aw_buffer.sink.p.addr.eq(axi.awaddr),
            aw_buffer.sink.p.len.eq(axi.awlen),
            aw_buffer.sink.p.size.eq(axi.awsize),
            aw_buffer.sink.p.burst.eq(axi.awburst),
        ]
        if axi.id_width:
            m.d.comb += aw_buffer.sink.p.id.eq(axi.awid)

        aw = make_stream(axl, path=("aw_beat",))
        m.submodules.aw_burst2beat = aw_burst2beat = AXIBurst2Beat(aw_buffer.source, aw)

        # Write Buffer -----------------------------------------------------------------------------
        w_layout = data.StructLayout({
            "data": axi.data_width,
            "strb": axi.data_width//8,
            "last": 1,
        })
        m.submodules.w_buffer = w_buffer = StreamFIFO(w_layout, buffer_depth, buffered=True)
        m.d.comb += [
            w_buffer.sink.valid.eq(axi.wvalid),
            axi.wready.eq(w_buffer.sink.ready),
            w_buffer.sink.p.data.eq(axi.wdata),
            w_buffer.sink.p.strb.eq(axi.wstrb),
            w_buffer.sink.p.last.eq(axi.wlast),
        ]

        # Write ID Buffer & Response ---------------------------------------------------------------
        m.submodules.id_buffer = id_buffer = StreamFIFO({"id": id_width}, buffer_depth)
        m.submodules.resp_buffer = resp_buffer = StreamFIFO(
            {"id": id_width, "resp": 2}, buffer_depth)
        m.d.comb += [
            id_buffer.sink.valid.eq(aw.valid & aw_burst2beat.first & aw.ready),
            id_buffer.sink.p.id.eq(aw.p.id),
        ]
        with m.If(w_buffer.source.valid & w_buffer.source.p.last & w_buffer.source.ready):
            m.d.comb += [
                resp_buffer.sink.valid.eq(1),
                resp_buffer.sink.p.resp.eq(RESP_OKAY),
                resp_buffer.sink.p.id.eq(id_buffer.source.p.id),
                id_buffer.source.ready.eq(1),
            ]
        m.d.comb += [
            axi.bvalid.eq(resp_buffer.source.valid),
            resp_buffer.source.ready.eq(axi.bready),
            axi.bresp.eq(resp_buffer.source.p.resp),
        ]
        if axi.id_width:
            m.d.comb += axi.bid.eq(resp_buffer.source.p.id)

        # Write Buffer reservation -----------------------------------------------------------------
        # - Incremented when data cmd is sent.
        # - Decremented when data is read.
        w_buffer_queue   = Signal()
        w_buffer_dequeue = Signal()
        w_buffer_level   = Signal(range(buffer_depth + 1))
        can_write        = Signal()
        m.d.comb += [
            w_buffer_queue.eq(self.cmd_valid & self.cmd_ready),
            w_buffer_dequeue.eq(w_buffer.source.valid & w_buffer.source.ready),
        ]
        with m.If(w_buffer_queue):
            with m.If(~w_buffer_dequeue):
                m.d.sync += w_buffer_level.eq(w_buffer_level + 1)
        with m.Elif(w_buffer_dequeue):
            m.d.sync += w_buffer_level.eq(w_buffer_level - 1)
        m.d.comb += can_write.eq(w_buffer.level > w_buffer_level)

        # Command ----------------------------------------------------------------------------------
        # Accept and send command to the controller only if:
        # - Address & Data request are *both* valid.
        # - Data buffer is not empty.
        m.d.comb += [
            self.cmd_request.eq(aw.valid & can_write),
            self.cmd_valid.eq(self.cmd_request & self.cmd_grant),
            self.cmd_last.eq(aw_burst2beat.last),
            self.cmd_addr.eq((aw.p.addr - self.base_address) >> ashift),
            aw.ready.eq(self.cmd_valid & self.cmd_ready),
        ]

        # Write Data -------------------------------------------------------------------------------
        w_buffer_send = Signal()
        m.d.comb += [
            # Only send write data after a matching write command has been accepted. This keeps
            # delayed native wdata_ready pulses from consuming data ahead of the command stream.
            w_buffer_send.eq((w_buffer_level != 0) | w_buffer_queue),
            port.wdata.valid.eq(w_buffer.source.valid & w_buffer_send),
            port.wdata.p.data.eq(w_buffer.source.p.data),
            port.wdata.p.we.eq(w_buffer.source.p.strb),
            w_buffer.source.ready.eq(port.wdata.ready & w_buffer_send),
        ]
        return m


class AXI2NativeR(Elaboratable):
    def __init__(self, axi, port, buffer_depth, base_address):
        assert axi.data_width == port.data_width
        self.axi          = axi
        self.port         = port
        self.buffer_depth = buffer_depth
        self.base_address = base_address
        self.cmd_request  = Signal()
        self.cmd_grant    = Signal()
        # Command outputs, muxed onto port.cmd by AXI2Native (single driver).
        self.cmd_addr  = Signal(len(port.cmd.p.addr))
        self.cmd_last  = Signal()
        self.cmd_ready = Signal()  # driven by AXI2Native
        self.cmd_valid = Signal()

    def elaborate(self, platform):
        m = Module()
        axi  = self.axi
        port = self.port
        buffer_depth = self.buffer_depth
        id_width = max(axi.id_width, 1)

        ashift = exact_log2(port.data_width//8)

        # Burst to Beat ----------------------------------------------------------------------------
        axl = ax_layout(axi.addr_width, axi.id_width)
        m.submodules.ar_buffer = ar_buffer = StreamBuffer(axl)
        m.d.comb += [
            ar_buffer.sink.valid.eq(axi.arvalid),
            axi.arready.eq(ar_buffer.sink.ready),
            ar_buffer.sink.p.addr.eq(axi.araddr),
            ar_buffer.sink.p.len.eq(axi.arlen),
            ar_buffer.sink.p.size.eq(axi.arsize),
            ar_buffer.sink.p.burst.eq(axi.arburst),
        ]
        if axi.id_width:
            m.d.comb += ar_buffer.sink.p.id.eq(axi.arid)

        ar = make_stream(axl, path=("ar_beat",))
        m.submodules.ar_burst2beat = ar_burst2beat = AXIBurst2Beat(ar_buffer.source, ar)

        # Read buffer ------------------------------------------------------------------------------
        m.submodules.r_buffer = r_buffer = StreamFIFO(
            {"data": axi.data_width}, buffer_depth, buffered=True)

        # Read Buffer reservation ------------------------------------------------------------------
        # - Incremented when data is planned to be queued.
        # - Decremented when data is dequeued.
        r_buffer_queue   = Signal()
        r_buffer_dequeue = Signal()
        r_buffer_level   = Signal(range(buffer_depth + 1))
        can_read         = Signal()
        m.d.comb += [
            r_buffer_queue.eq(self.cmd_valid & self.cmd_ready),
            r_buffer_dequeue.eq(r_buffer.source.valid & r_buffer.source.ready),
        ]
        with m.If(r_buffer_queue):
            with m.If(~r_buffer_dequeue):
                m.d.sync += r_buffer_level.eq(r_buffer_level + 1)
        with m.Elif(r_buffer_dequeue):
            m.d.sync += r_buffer_level.eq(r_buffer_level - 1)
        m.d.comb += can_read.eq(r_buffer_level != buffer_depth)

        # Read ID Buffer ---------------------------------------------------------------------------
        m.submodules.id_buffer = id_buffer = StreamFIFO(
            {"id": id_width, "last": 1}, buffer_depth)
        m.d.comb += [
            id_buffer.sink.valid.eq(ar.valid & ar.ready),
            id_buffer.sink.p.last.eq(ar_burst2beat.last),
            id_buffer.sink.p.id.eq(ar.p.id),
            axi.rlast.eq(id_buffer.source.p.last),
            id_buffer.source.ready.eq(axi.rvalid & axi.rready),
        ]
        if axi.id_width:
            m.d.comb += axi.rid.eq(id_buffer.source.p.id)

        # Command ----------------------------------------------------------------------------------
        m.d.comb += [
            self.cmd_request.eq(ar.valid & can_read),
            self.cmd_valid.eq(self.cmd_request & self.cmd_grant),
            self.cmd_last.eq(ar_burst2beat.last),
            self.cmd_addr.eq((ar.p.addr - self.base_address) >> ashift),
            ar.ready.eq(self.cmd_valid & self.cmd_ready),
        ]

        # Read data --------------------------------------------------------------------------------
        m.d.comb += [
            r_buffer.sink.valid.eq(port.rdata.valid),
            port.rdata.ready.eq(r_buffer.sink.ready),
            r_buffer.sink.p.data.eq(port.rdata.p.data),
            axi.rvalid.eq(r_buffer.source.valid),
            r_buffer.source.ready.eq(axi.rready),
            axi.rdata.eq(r_buffer.source.p.data),
            axi.rresp.eq(RESP_OKAY),
        ]
        return m


class AXI2Native(Elaboratable):
    """AXI4 slave to NativePort bridge with write/read arbitration."""
    def __init__(self, axi, port, w_buffer_depth=16, r_buffer_depth=16, base_address=0x00000000):
        self.axi   = axi
        self.port  = port
        self.write = AXI2NativeW(axi, port, w_buffer_depth, base_address)
        self.read  = AXI2NativeR(axi, port, r_buffer_depth, base_address)

    def elaborate(self, platform):
        m = Module()
        port = self.port
        m.submodules.write = self.write
        m.submodules.read  = self.read

        # Write / Read arbitration -----------------------------------------------------------------
        m.submodules.arbiter = arbiter = RoundRobin(2)
        m.d.comb += arbiter.ce.eq(~port.cmd.valid | (port.cmd.ready & port.cmd.p.last))
        for i, master in enumerate([self.write, self.read]):
            m.d.comb += arbiter.request[i].eq(master.cmd_request)
            m.d.comb += master.cmd_grant.eq(arbiter.grant == i)

        # Command mux (single driver for port.cmd) --------------------------------------------------
        with m.If(arbiter.grant == 0):
            m.d.comb += [
                port.cmd.valid.eq(self.write.cmd_valid),
                port.cmd.p.we.eq(1),
                port.cmd.p.addr.eq(self.write.cmd_addr),
                port.cmd.p.last.eq(self.write.cmd_last),
                self.write.cmd_ready.eq(port.cmd.ready),
            ]
        with m.Else():
            m.d.comb += [
                port.cmd.valid.eq(self.read.cmd_valid),
                port.cmd.p.we.eq(0),
                port.cmd.p.addr.eq(self.read.cmd_addr),
                port.cmd.p.last.eq(self.read.cmd_last),
                self.read.cmd_ready.eq(port.cmd.ready),
            ]
        return m
