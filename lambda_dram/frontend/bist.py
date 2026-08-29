#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2016 Tim 'mithro' Ansell <mithro@mithis.com>
# SPDX-License-Identifier: BSD-2-Clause

"""Built-In Self-Test (BIST) generator/checker for NativePorts.

``BISTGenerator`` writes a counter or PRBS31 pattern to a DRAM address range;
``BISTChecker`` reads it back and counts errors. Both use the DMA engines and
expose plain control/status signals (wrap them with CSRs at the SoC level as
needed).
"""

from functools import reduce
from math import ceil
from operator import xor

from amaranth.hdl import *
from amaranth.utils import exact_log2

from lambda_dram.frontend.dma import DMAReader, DMAWriter

# LFSR ---------------------------------------------------------------------------------------------

class LFSR(Elaboratable):
    """Linear-Feedback Shift Register to generate a pseudo-random sequence."""
    def __init__(self, n_out, n_state, taps):
        self.n_out   = n_out
        self.n_state = n_state
        self.taps    = taps
        self.ce = Signal()
        self.o  = Signal(n_out)

    def elaborate(self, platform):
        m = Module()
        state  = Signal(self.n_state)
        curval = [state[i] for i in range(self.n_state)]
        curval += [C(0)]*(self.n_out - self.n_state)
        for i in range(self.n_out):
            nv = ~reduce(xor, [curval[tap] for tap in self.taps])
            curval.insert(0, nv)
            curval.pop()

        with m.If(self.ce):
            m.d.sync += state.eq(Cat(*curval[:self.n_state]))
        m.d.comb += self.o.eq(Cat(*curval))
        return m

# Counter ------------------------------------------------------------------------------------------

class Counter(Elaboratable):
    """Simple incremental counter."""
    def __init__(self, n_out):
        self.ce = Signal()
        self.o  = Signal(n_out)

    def elaborate(self, platform):
        m = Module()
        with m.If(self.ce):
            m.d.sync += self.o.eq(self.o + 1)
        return m

# Generator ----------------------------------------------------------------------------------------

class Generator(Elaboratable):
    """Address/Data generator: counter or LFSR (PRBS)."""
    def __init__(self, n_out, n_state, taps):
        self.random_enable = Signal()
        self.ce = Signal()
        self.o  = Signal(n_out)
        self.lfsr  = LFSR(n_out, n_state, taps)
        self.count = Counter(n_out)

    def elaborate(self, platform):
        m = Module()
        m.submodules.lfsr  = self.lfsr
        m.submodules.count = self.count
        m.d.comb += [
            self.lfsr.ce.eq(self.ce),
            self.count.ce.eq(self.ce),
        ]
        with m.If(self.random_enable):
            m.d.comb += self.o.eq(self.lfsr.o)
        with m.Else():
            m.d.comb += self.o.eq(self.count.o)
        return m

# BISTGenerator ------------------------------------------------------------------------------------

class BISTGenerator(Elaboratable):
    """Write a test pattern to a DRAM address range.

    Control/status (byte addresses; range size must be a power of 2 when
    ``random_addr`` is used):
    - start (pulse), done, base, end, length, random_data, random_addr, ticks.
    """
    def __init__(self, port):
        self.port   = port
        ashift = exact_log2(port.data_width//8)
        awidth = port.address_width + ashift
        self.ashift, self.awidth = ashift, awidth

        self.start       = Signal()
        self.done        = Signal()
        self.base        = Signal(awidth)
        self.end         = Signal(awidth)
        self.length      = Signal(awidth)
        self.random_data = Signal()
        self.random_addr = Signal()
        self.ticks       = Signal(32)

        self.dma = DMAWriter(port)

    def elaborate(self, platform):
        m = Module()
        port   = self.port
        ashift = self.ashift

        m.submodules.data_gen = data_gen = Generator(31, n_state=31, taps=[27, 30])  # PRBS31
        m.submodules.addr_gen = addr_gen = Generator(31, n_state=31, taps=[27, 30])
        m.d.comb += [
            data_gen.random_enable.eq(self.random_data),
            addr_gen.random_enable.eq(self.random_addr),
        ]

        # Mask random address to the range <base, end); range size must be a power of 2.
        addr_mask = Signal(self.awidth)
        m.d.comb += addr_mask.eq((self.end - self.base) - 1)

        m.submodules.dma = dma = self.dma

        cmd_counter = Signal(port.address_width, reset_less=True)

        with m.FSM():
            with m.State("IDLE"):
                m.d.sync += self.ticks.eq(0)
                with m.If(self.start):
                    m.d.sync += cmd_counter.eq(0)
                    m.next = "RUN"
            with m.State("RUN"):
                m.d.comb += dma.sink.valid.eq(1)
                m.d.sync += self.ticks.eq(self.ticks + 1)
                with m.If(dma.sink.ready):
                    m.d.comb += [
                        data_gen.ce.eq(1),
                        addr_gen.ce.eq(1),
                    ]
                    m.d.sync += cmd_counter.eq(cmd_counter + 1)
                    with m.If(cmd_counter == ((self.length >> ashift) - 1)):
                        m.next = "AWAIT-FIFO-EMPTY"
            with m.State("AWAIT-FIFO-EMPTY"):
                with m.If(~dma.fifo.source.valid):
                    m.next = "DONE"
            with m.State("DONE"):
                m.d.comb += self.done.eq(1)
                with m.If(self.start):
                    m.d.sync += [
                        cmd_counter.eq(0),
                        self.ticks.eq(0),
                    ]
                    m.next = "RUN"

        m.d.comb += [
            dma.sink.p.address.eq((self.base >> ashift) + (addr_gen.o & (addr_mask >> ashift))),
            dma.sink.p.data.eq(
                Cat(*[data_gen.o for _ in range(ceil(port.data_width/31))])[:port.data_width]),
            dma.sink.p.last.eq(cmd_counter == ((self.length >> ashift) - 1)),
        ]
        return m

# BISTChecker --------------------------------------------------------------------------------------

class BISTChecker(Elaboratable):
    """Read back a test pattern from a DRAM address range and count errors."""
    def __init__(self, port):
        self.port   = port
        ashift = exact_log2(port.data_width//8)
        awidth = port.address_width + ashift
        self.ashift, self.awidth = ashift, awidth

        self.start       = Signal()
        self.done        = Signal()
        self.base        = Signal(awidth)
        self.end         = Signal(awidth)
        self.length      = Signal(awidth)
        self.random_data = Signal()
        self.random_addr = Signal()
        self.ticks       = Signal(32)
        self.errors      = Signal(32)

        self.dma = DMAReader(port)

    def elaborate(self, platform):
        m = Module()
        port   = self.port
        ashift = self.ashift

        m.submodules.data_gen = data_gen = Generator(31, n_state=31, taps=[27, 30])  # PRBS31
        m.submodules.addr_gen = addr_gen = Generator(31, n_state=31, taps=[27, 30])
        m.d.comb += [
            data_gen.random_enable.eq(self.random_data),
            addr_gen.random_enable.eq(self.random_addr),
        ]

        addr_mask = Signal(self.awidth)
        m.d.comb += addr_mask.eq((self.end - self.base) - 1)

        m.submodules.dma = dma = self.dma

        # Address FSM ------------------------------------------------------------------------------
        cmd_counter = Signal(port.address_width, reset_less=True)
        with m.FSM(name="cmd_fsm"):
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += cmd_counter.eq(0)
                    m.next = "RUN"
            with m.State("RUN"):
                m.d.comb += dma.sink.valid.eq(1)
                with m.If(dma.sink.ready):
                    m.d.comb += addr_gen.ce.eq(1)
                    m.d.sync += cmd_counter.eq(cmd_counter + 1)
                    with m.If(cmd_counter == ((self.length >> ashift) - 1)):
                        m.next = "DONE"
            with m.State("DONE"):
                with m.If(self.start):
                    m.d.sync += cmd_counter.eq(0)
                    m.next = "RUN"

        m.d.comb += [
            dma.sink.p.address.eq((self.base >> ashift) + (addr_gen.o & (addr_mask >> ashift))),
            dma.sink.p.last.eq(cmd_counter == ((self.length >> ashift) - 1)),
        ]

        # Data FSM ---------------------------------------------------------------------------------
        data_counter = Signal(port.address_width, reset_less=True)
        expected     = Signal(port.data_width)
        m.d.comb += expected.eq(
            Cat(*[data_gen.o for _ in range(ceil(port.data_width/31))])[:port.data_width])

        with m.FSM(name="data_fsm"):
            with m.State("IDLE"):
                m.d.sync += self.ticks.eq(0)
                with m.If(self.start):
                    m.d.sync += [
                        data_counter.eq(0),
                        self.errors.eq(0),
                    ]
                    m.next = "RUN"
            with m.State("RUN"):
                m.d.comb += dma.source.ready.eq(1)
                m.d.sync += self.ticks.eq(self.ticks + 1)
                with m.If(dma.source.valid):
                    m.d.comb += data_gen.ce.eq(1)
                    m.d.sync += data_counter.eq(data_counter + 1)
                    with m.If(dma.source.p.data != expected):
                        m.d.sync += self.errors.eq(self.errors + 1)
                    with m.If(data_counter == ((self.length >> ashift) - 1)):
                        m.next = "DONE"
            with m.State("DONE"):
                m.d.comb += self.done.eq(1)
                with m.If(self.start):
                    m.d.sync += [
                        data_counter.eq(0),
                        self.errors.eq(0),
                        self.ticks.eq(0),
                    ]
                    m.next = "RUN"
        return m
