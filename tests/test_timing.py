#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the tXXD/tFAW timing controllers."""

import pytest

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.common import tXXDController, tFAWController


def run_sim(dut, tb):
    sim = Simulator(dut)
    sim.add_clock(1e-8, if_exists=True)
    sim.add_testbench(tb)
    sim.run()


@pytest.mark.parametrize("txxd", [2, 3, 5])
def test_txxd_controller(txxd):
    dut = tXXDController(txxd)

    async def tb(ctx):
        # Wait for startup (ready after at most txxd cycles).
        for _ in range(txxd + 1):
            await ctx.tick()
        assert ctx.get(dut.ready) == 1
        # Pulse valid.
        ctx.set(dut.valid, 1)
        await ctx.tick()
        ctx.set(dut.valid, 0)
        # ready must be low for txxd-1 cycles after the valid cycle.
        for i in range(txxd - 1):
            assert ctx.get(dut.ready) == 0, f"ready high too early at {i}"
            await ctx.tick()
        assert ctx.get(dut.ready) == 1

    run_sim(dut, tb)


def test_txxd_controller_none():
    dut = tXXDController(None)

    async def tb(ctx):
        await ctx.delay(1e-8)
        assert ctx.get(dut.ready) == 1

    run_sim(dut, tb)


def test_tfaw_controller():
    tfaw = 8
    dut = tFAWController(tfaw)

    async def tb(ctx):
        await ctx.tick()
        # Issue 4 ACTs in a burst: after the 4th, ready must drop.
        for i in range(4):
            assert ctx.get(dut.ready) == 1, f"not ready before ACT {i}"
            ctx.set(dut.valid, 1)
            await ctx.tick()
            ctx.set(dut.valid, 0)
        assert ctx.get(dut.ready) == 0
        # Ready must return once the first ACT leaves the tFAW window.
        for _ in range(tfaw):
            await ctx.tick()
        assert ctx.get(dut.ready) == 1

    run_sim(dut, tb)
