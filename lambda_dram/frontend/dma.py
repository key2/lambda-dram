#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2021 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# SPDX-License-Identifier: BSD-2-Clause

"""Direct Memory Access (DMA) reader and writer for NativePorts."""

from amaranth.hdl import *

from lambda_dram.stream_utils import StreamFIFO, make_stream


class DMAReader(Elaboratable):
    """Read data from DRAM memory.

    For every address written to ``sink``, one DRAM word is produced on
    ``source``.

    Parameters
    ----------
    port : NativePort
        Port on the DRAM controller to read from.
    fifo_depth : int
        How many read results the output FIFO can hold (i.e. how many read
        requests can be outstanding at once).
    """
    def __init__(self, port, fifo_depth=16, fifo_buffered=False):
        self.port       = port
        self.fifo_depth = fifo_depth
        self.fifo_buffered = fifo_buffered
        self.enable = Signal(init=1)
        self.sink   = make_stream({"address": port.address_width, "last": 1},
                                  path=("dma_rd_sink",))
        self.source = make_stream({"data": port.data_width, "last": 1},
                                  path=("dma_rd_source",))

    def elaborate(self, platform):
        m = Module()
        port   = self.port
        sink   = self.sink
        source = self.source
        cmd, rdata = port.cmd, port.rdata

        # Reservation FIFO -------------------------------------------------------------------------
        m.submodules.res_fifo = res_fifo = StreamFIFO({"last": 1}, self.fifo_depth)

        # Request issuance -------------------------------------------------------------------------
        m.d.comb += [
            cmd.p.we.eq(0),
            cmd.p.addr.eq(sink.p.address),
            cmd.p.last.eq(sink.p.last),
            cmd.valid.eq(self.enable & sink.valid & res_fifo.sink.ready),
            sink.ready.eq(self.enable & cmd.ready & res_fifo.sink.ready),
            res_fifo.sink.valid.eq(cmd.valid & cmd.ready),
            res_fifo.sink.p.last.eq(cmd.p.last),
        ]

        # Data FIFO --------------------------------------------------------------------------------
        m.submodules.fifo = fifo = StreamFIFO(
            {"data": port.data_width}, self.fifo_depth, buffered=self.fifo_buffered)

        m.d.comb += [
            fifo.sink.valid.eq(rdata.valid),
            rdata.ready.eq(fifo.sink.ready),
            fifo.sink.p.data.eq(rdata.p.data),
            source.p.data.eq(fifo.source.p.data),
        ]
        with m.If(res_fifo.source.valid):
            m.d.comb += [
                source.valid.eq(fifo.source.valid),
                source.p.last.eq(res_fifo.source.p.last),
            ]
        m.d.comb += [
            # Flush FIFO/reservation counter when disabled.
            fifo.source.ready.eq(source.ready | ~self.enable),
            res_fifo.source.ready.eq(fifo.source.valid & fifo.source.ready),
        ]
        return m


class DMAWriter(Elaboratable):
    """Write data to DRAM memory.

    Parameters
    ----------
    port : NativePort
        Port on the DRAM controller to write to.
    fifo_depth : int
        How many write requests can be outstanding at once.
    """
    def __init__(self, port, fifo_depth=16, fifo_buffered=False):
        self.port       = port
        self.fifo_depth = fifo_depth
        self.fifo_buffered = fifo_buffered
        self.sink = make_stream({
            "address": port.address_width,
            "data":    port.data_width,
            "last":    1,
        }, path=("dma_wr_sink",))
        # Created here so users (e.g. BIST) can observe the FIFO level/occupancy.
        self.fifo = StreamFIFO(
            {"data": port.data_width}, self.fifo_depth, buffered=self.fifo_buffered)

    def elaborate(self, platform):
        m = Module()
        port = self.port
        sink = self.sink
        cmd, wdata = port.cmd, port.wdata

        m.submodules.fifo = fifo = self.fifo

        m.d.comb += [
            cmd.p.we.eq(1),
            cmd.p.addr.eq(sink.p.address),
            cmd.p.last.eq(sink.p.last),
            cmd.valid.eq(fifo.sink.ready & sink.valid),
            sink.ready.eq(fifo.sink.ready & cmd.ready),
            fifo.sink.valid.eq(sink.valid & cmd.ready),
            fifo.sink.p.data.eq(sink.p.data),
        ]

        m.d.comb += [
            wdata.p.we.eq(2**(port.data_width//8) - 1),
            wdata.valid.eq(fifo.source.valid),
            fifo.source.ready.eq(wdata.ready),
            wdata.p.data.eq(fifo.source.p.data),
        ]
        return m
