#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM bandwidth measurement."""

from amaranth.hdl import *

from amaranth_soc import csr


class Bandwidth(Elaboratable):
    """Measures DRAM bandwidth.

    Counts the read/write commands accepted by the Multiplexer during fixed
    periods of ``2**period_bits`` cycles. Writing the ``update`` CSR copies the
    counts of the last finished period into the status registers:

        bandwidth [bits/s] = (nreads + nwrites) * data_width * clk_freq / 2**period_bits

    Exposed as a CSR bus (``self.bus``) with registers:
    update (w), nreads (r), nwrites (r), data_width (r).

    Parameters
    ----------
    cmd : CommandRequestRW
        Multiplexer endpoint on which all read/write requests are sent
        (typically ``multiplexer choose_req`` command).
    data_width : int
        DRAM data width (for bandwidth computation by software).
    period_bits : int
        Measurement period length = 2**period_bits cycles.
    """
    def __init__(self, cmd, data_width, period_bits=24,
                 csr_addr_width=4, csr_data_width=32):
        self.cmd         = cmd
        self.data_width  = data_width
        self.period_bits = period_bits

        regs = csr.Builder(addr_width=csr_addr_width, data_width=csr_data_width)
        self._update = regs.add("update", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._nreads = regs.add("nreads", csr.Register(
            {"v": csr.Field(csr.action.R, period_bits + 1)}, access="r"))
        self._nwrites = regs.add("nwrites", csr.Register(
            {"v": csr.Field(csr.action.R, period_bits + 1)}, access="r"))
        self._data_width = regs.add("data_width", csr.Register(
            {"v": csr.Field(csr.action.R, 16)}, access="r"))
        self._bridge = csr.Bridge(regs.as_memory_map())
        self.bus = self._bridge.bus

    def elaborate(self, platform):
        m = Module()
        m.submodules.bridge = self._bridge
        cmd         = self.cmd
        period_bits = self.period_bits

        m.d.comb += self._data_width.f.v.r_data.eq(self.data_width)

        cmd_valid    = Signal()
        cmd_ready    = Signal()
        cmd_is_read  = Signal()
        cmd_is_write = Signal()
        m.d.sync += [
            cmd_valid.eq(cmd.valid),
            cmd_ready.eq(cmd.ready),
            cmd_is_read.eq(cmd.is_read),
            cmd_is_write.eq(cmd.is_write),
        ]

        counter   = Signal(period_bits)
        period    = Signal()
        nreads    = Signal(period_bits + 1)
        nwrites   = Signal(period_bits + 1)
        nreads_r  = Signal(period_bits + 1)
        nwrites_r = Signal(period_bits + 1)

        m.d.sync += Cat(counter, period).eq(counter + 1)
        with m.If(period):
            m.d.sync += [
                nreads_r.eq(nreads),
                nwrites_r.eq(nwrites),
                nreads.eq(0),
                nwrites.eq(0),
            ]
            # Don't miss a command on the period boundary.
            with m.If(cmd_valid & cmd_ready):
                with m.If(cmd_is_read):
                    m.d.sync += nreads.eq(1)
                with m.If(cmd_is_write):
                    m.d.sync += nwrites.eq(1)
        with m.Elif(cmd_valid & cmd_ready):
            with m.If(cmd_is_read):
                m.d.sync += nreads.eq(nreads + 1)
            with m.If(cmd_is_write):
                m.d.sync += nwrites.eq(nwrites + 1)

        nreads_status  = Signal(period_bits + 1)
        nwrites_status = Signal(period_bits + 1)
        with m.If(self._update.f.v.w_stb):
            m.d.sync += [
                nreads_status.eq(nreads_r),
                nwrites_status.eq(nwrites_r),
            ]
        m.d.comb += [
            self._nreads.f.v.r_data.eq(nreads_status),
            self._nwrites.f.v.r_data.eq(nwrites_status),
        ]
        return m
