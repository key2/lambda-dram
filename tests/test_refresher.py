#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the Refresher."""

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.common import PhySettings, GeomSettings, TimingSettings
from lambda_dram.core.controller import ControllerSettings
from lambda_dram.core.refresher import Refresher


def make_settings(tREFI=100, tRP=3, tRFC=16, tZQCS=None):
    settings = ControllerSettings()
    settings.phy = PhySettings(
        phytype="model", memtype="DDR3", databits=16, dfi_databits=32,
        nphases=4, rdphase=2, wrphase=3, cl=6, cwl=5, read_latency=8, write_latency=1)
    settings.geom = GeomSettings(bankbits=2, rowbits=11, colbits=5)
    settings.timing = TimingSettings(
        tRP=tRP, tRCD=3, tWR=3, tWTR=2, tREFI=tREFI, tRFC=tRFC,
        tFAW=5, tCCD=1, tRRD=2, tRC=6, tRAS=5, tZQCS=tZQCS)
    return settings


def test_refresher_sequence():
    tREFI, tRP, tRFC = 100, 3, 16
    settings = make_settings(tREFI=tREFI, tRP=tRP, tRFC=tRFC)
    dut = Refresher(settings, clk_freq=100e6)
    cmd = dut.cmd

    async def tb(ctx):
        # Wait for the refresher to request a refresh (tREFI).
        cycles = 0
        while not ctx.get(cmd.valid):
            await ctx.tick()
            cycles += 1
            assert cycles < 2*tREFI, "no refresh request"
        assert cycles >= tREFI - 2

        # Grant it (bank machines idle).
        ctx.set(cmd.ready, 1)

        # Expect Precharge-All then Auto-Refresh, tRP apart; then last after tRFC.
        pre_cycle = ref_cycle = last_cycle = None
        t = 0
        while last_cycle is None:
            _, _, cas, ras, we, a, last = await ctx.tick().sample(
                cmd.cas, cmd.ras, cmd.we, cmd.a, cmd.last)
            if ras and we and not cas:
                assert pre_cycle is None, "duplicate PRE"
                pre_cycle = t
                assert a == 2**10  # Precharge All
            if ras and cas and not we:
                assert ref_cycle is None, "duplicate REF"
                ref_cycle = t
            if last:
                last_cycle = t
            t += 1
            assert t < tREFI, "refresh sequence too long"

        assert pre_cycle is not None and ref_cycle is not None
        assert ref_cycle - pre_cycle == tRP, f"PRE->REF spacing {ref_cycle - pre_cycle} != {tRP}"
        assert last_cycle - ref_cycle == tRFC, f"REF->last spacing {last_cycle - ref_cycle} != {tRFC}"

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_refresher_periodic():
    tREFI = 100
    settings = make_settings(tREFI=tREFI)
    dut = Refresher(settings, clk_freq=100e6)
    cmd = dut.cmd

    async def tb(ctx):
        ctx.set(cmd.ready, 1)
        # Count refresh sequences over several tREFI periods.
        refs = []
        for t in range(5*tREFI):
            _, _, cas, ras, we = await ctx.tick().sample(cmd.cas, cmd.ras, cmd.we)
            if ras and cas and not we:
                refs.append(t)
        assert len(refs) >= 4, f"expected >=4 refreshes, got {len(refs)}"
        deltas = [b - a for a, b in zip(refs, refs[1:])]
        for d in deltas:
            assert tREFI - 10 <= d <= tREFI + 10, f"refresh period {d} not ~{tREFI}"

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
