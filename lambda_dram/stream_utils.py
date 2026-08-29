#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Small stream helpers built on amaranth.lib.stream interfaces.

These provide the LiteX-stream-style primitives (Buffer, SyncFIFO,
ClockDomainCrossing, stride converters) needed by the lambda-dram frontends.
"""

from amaranth.hdl import *
from amaranth.lib import data, fifo, stream
from amaranth.utils import exact_log2


def make_stream(layout, path=("ep",)):
    """Create a stream interface with a StructLayout payload."""
    if isinstance(layout, dict):
        layout = data.StructLayout(layout)
    return stream.Signature(layout).create(path=path)


def connect_stream(m, source, sink):
    """Connect a stream source to a stream sink with plain assignments."""
    m.d.comb += [
        sink.valid.eq(source.valid),
        source.ready.eq(sink.ready),
        sink.payload.eq(source.payload),
    ]


class StreamBuffer(Elaboratable):
    """One-deep register stage (LiteX ``stream.Buffer`` equivalent)."""
    def __init__(self, layout):
        self.layout = layout
        self.sink   = make_stream(layout, path=("buf_sink",))
        self.source = make_stream(layout, path=("buf_source",))

    def elaborate(self, platform):
        m = Module()
        valid_r = Signal()
        with m.If(self.sink.valid & self.sink.ready):
            m.d.sync += [
                valid_r.eq(1),
                self.source.payload.eq(self.sink.payload),
            ]
        with m.Elif(self.source.ready):
            m.d.sync += valid_r.eq(0)
        m.d.comb += [
            self.sink.ready.eq(~valid_r | self.source.ready),
            self.source.valid.eq(valid_r),
        ]
        return m


class StreamFIFO(Elaboratable):
    """Synchronous stream FIFO (LiteX ``stream.SyncFIFO`` equivalent).

    ``depth == 0`` is a pass-through wire.
    """
    def __init__(self, layout, depth, buffered=False):
        self.layout = layout
        self.depth  = depth
        self.buffered = buffered
        self.sink   = make_stream(layout, path=("fifo_sink",))
        self.source = make_stream(layout, path=("fifo_source",))
        width = Shape.cast(data.StructLayout(layout) if isinstance(layout, dict) else layout).width
        self.width = width
        self.level = Signal(range(max(depth, 1) + 1))

    def elaborate(self, platform):
        m = Module()
        if self.depth == 0:
            connect_stream(m, self.sink, self.source)
            return m
        fifo_cls = fifo.SyncFIFOBuffered if self.buffered else fifo.SyncFIFO
        m.submodules.fifo = f = fifo_cls(width=self.width, depth=self.depth)
        m.d.comb += [
            f.w_data.eq(Value.cast(self.sink.payload)),
            f.w_en.eq(self.sink.valid),
            self.sink.ready.eq(f.w_rdy),
            self.source.payload.eq(f.r_data),
            self.source.valid.eq(f.r_rdy),
            f.r_en.eq(self.source.ready),
            self.level.eq(f.level),
        ]
        return m


class StreamAsyncFIFO(Elaboratable):
    """Clock-domain-crossing stream FIFO (LiteX ``stream.ClockDomainCrossing``)."""
    def __init__(self, layout, depth, w_domain, r_domain):
        self.layout   = layout
        self.depth    = depth
        self.w_domain = w_domain
        self.r_domain = r_domain
        self.sink   = make_stream(layout, path=("cdc_sink",))    # in w_domain
        self.source = make_stream(layout, path=("cdc_source",))  # in r_domain
        self.width = Shape.cast(
            data.StructLayout(layout) if isinstance(layout, dict) else layout).width

    def elaborate(self, platform):
        m = Module()
        m.submodules.fifo = f = fifo.AsyncFIFO(
            width=self.width, depth=self.depth,
            w_domain=self.w_domain, r_domain=self.r_domain)
        m.d.comb += [
            f.w_data.eq(Value.cast(self.sink.payload)),
            f.w_en.eq(self.sink.valid),
            self.sink.ready.eq(f.w_rdy),
            self.source.payload.eq(f.r_data),
            self.source.valid.eq(f.r_rdy),
            f.r_en.eq(self.source.ready),
        ]
        return m


class StreamConverter(Elaboratable):
    """Width converter for ``{"data": w}`` streams (LiteX ``stream.Converter``).

    Packs narrow beats into wide ones (up), splits wide beats into narrow ones
    (down), or passes through when widths are equal.
    """
    def __init__(self, width_from, width_to, reverse=False):
        self.width_from = width_from
        self.width_to   = width_to
        self.reverse    = reverse
        self.sink   = make_stream({"data": width_from}, path=("conv_sink",))
        self.source = make_stream({"data": width_to}, path=("conv_source",))

    def elaborate(self, platform):
        m = Module()
        if self.width_from == self.width_to:
            connect_stream(m, self.sink, self.source)
        elif self.width_from < self.width_to:
            m.submodules.up = up = StrideUpConverter(
                {"data": self.width_from}, {"data": self.width_to}, reverse=self.reverse)
            connect_stream(m, self.sink, up.sink)
            connect_stream(m, up.source, self.source)
        else:
            m.submodules.down = down = StrideDownConverter(
                {"data": self.width_from}, {"data": self.width_to}, reverse=self.reverse)
            connect_stream(m, self.sink, down.sink)
            connect_stream(m, down.source, self.source)
        return m


class StrideDownConverter(Elaboratable):
    """Split each wide beat into ``ratio`` narrow beats, per-field striding.

    ``layout_from`` fields must be exactly ``ratio`` times wider than
    ``layout_to`` fields (same field names).
    """
    def __init__(self, layout_from, layout_to, reverse=False):
        self.layout_from = data.StructLayout(layout_from) \
            if isinstance(layout_from, dict) else layout_from
        self.layout_to = data.StructLayout(layout_to) \
            if isinstance(layout_to, dict) else layout_to
        self.reverse = reverse
        ratios = set()
        for name, field in self.layout_to:
            ratios.add(self.layout_from[name].width // field.width)
        assert len(ratios) == 1, "All fields must have the same ratio"
        self.ratio  = ratios.pop()
        self.sink   = make_stream(self.layout_from, path=("down_sink",))
        self.source = make_stream(self.layout_to, path=("down_source",))

    def elaborate(self, platform):
        m = Module()
        ratio = self.ratio
        mux  = Signal(range(ratio))
        last = Signal()
        m.d.comb += [
            last.eq(mux == ratio - 1),
            self.source.valid.eq(self.sink.valid),
            self.sink.ready.eq(last & self.source.ready),
        ]
        with m.If(self.source.valid & self.source.ready):
            with m.If(last):
                m.d.sync += mux.eq(0)
            with m.Else():
                m.d.sync += mux.eq(mux + 1)
        for name, field in self.layout_to:
            src_field = getattr(self.sink.p, name)
            sel = (ratio - 1 - mux) if self.reverse else mux
            m.d.comb += getattr(self.source.p, name).eq(
                Value.cast(src_field).word_select(sel, field.width))
        return m


class StrideUpConverter(Elaboratable):
    """Pack ``ratio`` narrow beats into one wide beat, per-field striding."""
    def __init__(self, layout_from, layout_to, reverse=False):
        self.layout_from = data.StructLayout(layout_from) \
            if isinstance(layout_from, dict) else layout_from
        self.layout_to = data.StructLayout(layout_to) \
            if isinstance(layout_to, dict) else layout_to
        self.reverse = reverse
        ratios = set()
        for name, field in self.layout_from:
            ratios.add(self.layout_to[name].width // field.width)
        assert len(ratios) == 1, "All fields must have the same ratio"
        self.ratio  = ratios.pop()
        self.sink   = make_stream(self.layout_from, path=("up_sink",))
        self.source = make_stream(self.layout_to, path=("up_source",))

    def elaborate(self, platform):
        m = Module()
        ratio = self.ratio
        demux      = Signal(range(ratio))
        strobe_all = Signal()
        load_part  = Signal()
        m.d.comb += [
            self.sink.ready.eq(~strobe_all | self.source.ready),
            self.source.valid.eq(strobe_all),
            load_part.eq(self.sink.valid & self.sink.ready),
        ]
        with m.If(self.source.ready):
            m.d.sync += strobe_all.eq(0)
        with m.If(load_part):
            with m.If(demux == ratio - 1):
                m.d.sync += [
                    demux.eq(0),
                    strobe_all.eq(1),
                ]
            with m.Else():
                m.d.sync += demux.eq(demux + 1)
        for name, field in self.layout_from:
            dst_field = Value.cast(getattr(self.source.p, name))
            sel = (ratio - 1 - demux) if self.reverse else demux
            with m.If(load_part):
                m.d.sync += dst_field.word_select(sel, field.width).eq(
                    getattr(self.sink.p, name))
        return m
