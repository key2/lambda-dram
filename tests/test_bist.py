#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the DMA engines and BIST generator/checker."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.frontend.dma import DMAReader, DMAWriter
from lambda_dram.frontend.bist import BISTGenerator, BISTChecker

from helpers import make_core


def test_dma_write_read():
    m, core, phy, ports, module = make_core(nports=2)
    port_w, port_r = ports
    m.submodules.dma_w = dma_w = DMAWriter(port_w)
    m.submodules.dma_r = dma_r = DMAReader(port_r)
    dw = port_w.data_width

    def pattern(i):
        random.seed(i)
        return random.getrandbits(dw)

    N = 16

    async def tb(ctx):
        # Push N write requests through the DMA writer.
        for i in range(N):
            ctx.set(dma_w.sink.p.address, i)
            ctx.set(dma_w.sink.p.data, pattern(i))
            ctx.set(dma_w.sink.p.last, 1 if i == N - 1 else 0)
            ctx.set(dma_w.sink.valid, 1)
            await ctx.tick().until(dma_w.sink.ready)
        ctx.set(dma_w.sink.valid, 0)
        # Wait for the write FIFO to drain.
        for _ in range(300):
            await ctx.tick()
        # Read back through the DMA reader.
        got = []

        for i in range(N):
            ctx.set(dma_r.sink.p.address, i)
            ctx.set(dma_r.sink.p.last, 1 if i == N - 1 else 0)
            ctx.set(dma_r.sink.valid, 1)
            await ctx.tick().until(dma_r.sink.ready)
        ctx.set(dma_r.sink.valid, 0)
        ctx.set(dma_r.source.ready, 1)
        while len(got) < N:
            _, _, valid, data = await ctx.tick().sample(dma_r.source.valid, dma_r.source.p.data)
            if valid:
                got.append(data)
        for i, data in enumerate(got):
            assert data == pattern(i), f"word {i} mismatch"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def run_bist(random_data):
    m, core, phy, ports, module = make_core(nports=2)
    port_g, port_c = ports
    m.submodules.gen = gen = BISTGenerator(port_g)
    m.submodules.chk = chk = BISTChecker(port_c)

    length = 32 * (port_g.data_width//8)  # 32 words

    async def tb(ctx):
        # Generator pass.
        ctx.set(gen.base, 0)
        ctx.set(gen.end, length)
        ctx.set(gen.length, length)
        ctx.set(gen.random_data, 1 if random_data else 0)
        ctx.set(gen.start, 1)
        await ctx.tick()
        ctx.set(gen.start, 0)
        await ctx.tick().until(gen.done)
        # Checker pass.
        ctx.set(chk.base, 0)
        ctx.set(chk.end, length)
        ctx.set(chk.length, length)
        ctx.set(chk.random_data, 1 if random_data else 0)
        ctx.set(chk.start, 1)
        await ctx.tick()
        ctx.set(chk.start, 0)
        await ctx.tick().until(chk.done)
        errors = ctx.get(chk.errors)
        assert errors == 0, f"BIST reported {errors} errors"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_bist_counter():
    run_bist(random_data=False)


def test_bist_prbs():
    run_bist(random_data=True)


def test_bist_detects_errors():
    """The checker must detect corruption (checker run with different pattern)."""
    m, core, phy, ports, module = make_core(nports=2)
    port_g, port_c = ports
    m.submodules.gen = gen = BISTGenerator(port_g)
    m.submodules.chk = chk = BISTChecker(port_c)
    length = 16 * (port_g.data_width//8)

    async def tb(ctx):
        ctx.set(gen.base, 0)
        ctx.set(gen.end, length)
        ctx.set(gen.length, length)
        ctx.set(gen.random_data, 0)      # write counter pattern
        ctx.set(gen.start, 1)
        await ctx.tick()
        ctx.set(gen.start, 0)
        await ctx.tick().until(gen.done)
        ctx.set(chk.base, 0)
        ctx.set(chk.end, length)
        ctx.set(chk.length, length)
        ctx.set(chk.random_data, 1)      # expect PRBS pattern -> mismatch
        ctx.set(chk.start, 1)
        await ctx.tick()
        ctx.set(chk.start, 0)
        await ctx.tick().until(chk.done)
        errors = ctx.get(chk.errors)
        assert errors > 0, "checker failed to detect corruption"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
