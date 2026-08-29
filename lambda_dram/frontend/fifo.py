#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2018-2021 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2020 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM FIFO: use the DRAM as a (very large) FIFO buffer."""

from amaranth.hdl import *

from lambda_dram.frontend.dma import DMAReader, DMAWriter
from lambda_dram.stream_utils import (StreamFIFO, StreamConverter, make_stream,
                                      connect_stream)

# _DRAMFIFOCtrl --------------------------------------------------------------------------------------

class _DRAMFIFOCtrl(Elaboratable):
    """Level/pointer bookkeeping for the DRAM ring buffer."""
    def __init__(self, base, depth):
        self.base  = base
        self.depth = depth
        self.level = Signal(range(depth + 1))

        # To write buffer
        self.writable      = Signal()
        self.write_address = Signal(range(depth))
        # From write buffer
        self.write = Signal()
        # To read buffer
        self.readable     = Signal()
        self.read_address = Signal(range(depth))
        # From read buffer
        self.read = Signal()

    def elaborate(self, platform):
        m = Module()

        def inc(signal, modulo):
            if modulo == 2**len(signal):
                m.d.sync += signal.eq(signal + 1)
            else:
                with m.If(signal == modulo - 1):
                    m.d.sync += signal.eq(0)
                with m.Else():
                    m.d.sync += signal.eq(signal + 1)

        with m.If(self.write):
            inc(self.write_address, self.depth)
        with m.If(self.read):
            inc(self.read_address, self.depth)
        m.d.sync += self.level.eq(self.level + self.write - self.read)

        m.d.comb += [
            self.writable.eq(self.level < self.depth),
            self.readable.eq(self.level > 0),
        ]
        return m

# _DRAMFIFOWriter ------------------------------------------------------------------------------------

class _DRAMFIFOWriter(Elaboratable):
    """Writes incoming stream data into the DRAM ring buffer."""
    def __init__(self, data_width, port, ctrl, fifo_depth=16):
        self.data_width = data_width
        self.port = port
        self.ctrl = ctrl
        self.fifo_depth = fifo_depth
        self.sink = make_stream({"data": data_width}, path=("fifo_wr_sink",))

    def elaborate(self, platform):
        m = Module()
        ctrl = self.ctrl
        m.submodules.writer = writer = DMAWriter(self.port, fifo_depth=self.fifo_depth)
        m.d.comb += [
            writer.sink.valid.eq(self.sink.valid & ctrl.writable),
            writer.sink.p.address.eq(ctrl.base + ctrl.write_address),
            writer.sink.p.data.eq(self.sink.p.data),
        ]
        with m.If(writer.sink.valid & writer.sink.ready):
            m.d.comb += [
                self.sink.ready.eq(1),
                ctrl.write.eq(1),
            ]
        return m

# _DRAMFIFOReader ------------------------------------------------------------------------------------

class _DRAMFIFOReader(Elaboratable):
    """Reads data back from the DRAM ring buffer."""
    def __init__(self, data_width, port, ctrl, fifo_depth=16):
        self.data_width = data_width
        self.port = port
        self.ctrl = ctrl
        self.fifo_depth = fifo_depth
        self.source = make_stream({"data": data_width}, path=("fifo_rd_source",))

    def elaborate(self, platform):
        m = Module()
        ctrl = self.ctrl
        m.submodules.reader = reader = DMAReader(self.port, fifo_depth=self.fifo_depth)
        m.d.comb += [
            reader.sink.valid.eq(ctrl.readable),
            reader.sink.p.address.eq(ctrl.base + ctrl.read_address),
        ]
        with m.If(reader.sink.valid & reader.sink.ready):
            m.d.comb += ctrl.read.eq(1)
        m.d.comb += [
            self.source.valid.eq(reader.source.valid),
            reader.source.ready.eq(self.source.ready),
            self.source.p.data.eq(reader.source.p.data),
        ]
        return m

# _DRAMFIFO ------------------------------------------------------------------------------------------

class _DRAMFIFO(Elaboratable):
    """DRAM-backed FIFO at native port width (no conversion, no bypass)."""
    def __init__(self, data_width, base, depth, write_port, read_port,
                 writer_fifo_depth=16, reader_fifo_depth=16):
        self.data_width = data_width
        self.sink   = make_stream({"data": data_width}, path=("dram_fifo_sink",))
        self.source = make_stream({"data": data_width}, path=("dram_fifo_source",))
        self.ctrl   = _DRAMFIFOCtrl(base, depth)
        self.writer = _DRAMFIFOWriter(data_width, write_port, self.ctrl, writer_fifo_depth)
        self.reader = _DRAMFIFOReader(data_width, read_port, self.ctrl, reader_fifo_depth)

    def elaborate(self, platform):
        m = Module()
        m.submodules.ctrl   = self.ctrl
        m.submodules.writer = self.writer
        m.submodules.reader = self.reader
        connect_stream(m, self.sink, self.writer.sink)
        connect_stream(m, self.reader.source, self.source)
        return m

# DRAMFIFO -------------------------------------------------------------------------------------------

class DRAMFIFO(Elaboratable):
    """DRAM FIFO with automatic width conversion (LiteDRAMFIFO equivalent).

    ::

                         +----------+        +----------+
                    Sink |   Pre-   |        |   Post-  | Source
                +--------> Converter+--------> Converter+-------->
                         +----+-----+        +-----^----+
                              |   +------------+   |
                              +--->  DRAM FIFO +---+
                                  +------+-----+
                                         v
                                        DRAM

    The input/output stream data width is adapted to the DRAM port width with
    the pre/post converters; all data flows through the DRAM ring buffer.

    Note: when ``data_width < port.data_width``, the stream length must be a
    multiple of the width ratio (partial DRAM words would wait in the
    pre-converter). LiteDRAM's automatic bypass mode is not ported yet.

    Parameters
    ----------
    data_width : int
        FIFO stream data width.
    base : int
        FIFO base address in DRAM (bytes).
    depth : int
        FIFO depth (bytes).
    write_port, read_port : NativePort
        DRAM ports (from ``Crossbar.get_port()``).
    """
    def __init__(self, data_width, base, depth, write_port, read_port,
                 pre_fifo_depth=16, post_fifo_depth=16):
        assert write_port.data_width == read_port.data_width
        port_data_width = write_port.data_width
        assert data_width <= port_data_width
        data_width_ratio = port_data_width//data_width

        self.data_width = data_width
        self.sink   = make_stream({"data": data_width}, path=("fifo_sink",))
        self.source = make_stream({"data": data_width}, path=("fifo_source",))

        fifo_base  = int(base/(port_data_width/8))
        fifo_depth = int(depth/(port_data_width/8))
        pre_fifo_depth  = max(pre_fifo_depth, 2*data_width_ratio)
        post_fifo_depth = max(post_fifo_depth, 2*data_width_ratio)

        self.pre_fifo       = StreamFIFO({"data": data_width}, pre_fifo_depth)
        self.pre_converter  = StreamConverter(data_width, port_data_width)
        self.dram_fifo      = _DRAMFIFO(
            data_width = port_data_width,
            base       = fifo_base,
            depth      = fifo_depth,
            write_port = write_port,
            read_port  = read_port)
        self.post_converter = StreamConverter(port_data_width, data_width)
        self.post_fifo      = StreamFIFO({"data": data_width}, post_fifo_depth)

    def elaborate(self, platform):
        m = Module()
        m.submodules.pre_fifo       = self.pre_fifo
        m.submodules.pre_converter  = self.pre_converter
        m.submodules.dram_fifo      = self.dram_fifo
        m.submodules.post_converter = self.post_converter
        m.submodules.post_fifo      = self.post_fifo

        connect_stream(m, self.sink, self.pre_fifo.sink)
        connect_stream(m, self.pre_fifo.source, self.pre_converter.sink)
        connect_stream(m, self.pre_converter.source, self.dram_fifo.sink)
        connect_stream(m, self.dram_fifo.source, self.post_converter.sink)
        connect_stream(m, self.post_converter.source, self.post_fifo.sink)
        connect_stream(m, self.post_fifo.source, self.source)
        return m
