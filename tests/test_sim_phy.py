#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Unit tests for the pin-level DDR3 simulation PHY (serialization checks)."""

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.modules import MT41K64M16
from lambda_dram.phy.sim_ddr3 import SimDDR3PHY

SYS_PERIOD   = 10e-9
S16_PERIOD   = SYS_PERIOD/16
S16_OFFSET   = 0.2e-9


def make_phy():
    module = MT41K64M16(100e6, "1:4")
    phy = SimDDR3PHY(module, sys_clk_freq=100e6)
    m = Module()
    m.domains += ClockDomain("sys16x", reset_less=True)
    m.submodules.phy = phy
    return m, phy


def run(m, tbs):
    sim = Simulator(m)
    sim.add_clock(SYS_PERIOD)
    sim.add_clock(S16_PERIOD, domain="sys16x", phase=S16_OFFSET)
    for tb in tbs:
        sim.add_testbench(tb)
    sim.run()


def test_command_serialization():
    """A command on DFI phase p must appear on the pins for 4 ticks with a CK posedge centered."""
    m, phy = make_phy()
    dfi = phy.dfi

    async def tb(ctx):
        # Let alignment settle.
        for _ in range(4):
            await ctx.tick()
        # Issue an ACT-like command on phase 1 for one sys cycle and trace pins
        # at sys16x granularity in the same cycle (+ next one).
        p = dfi.phases[1]
        ctx.set(p.cs_n, 0)
        ctx.set(p.ras_n, 0)
        ctx.set(p.bank, 0x5)
        ctx.set(p.address, 0x123)

        events = []
        ck_prev = ctx.get(phy.ck)
        for t in range(32):
            await ctx.tick("sys16x")
            if t == 15:  # one sys cycle elapsed: deassert the command
                ctx.set(p.cs_n, 1)
                ctx.set(p.ras_n, 1)
            ck = ctx.get(phy.ck)
            cs_n = ctx.get(phy.cs_n)
            if ck and not ck_prev and not cs_n:  # CK posedge with CS asserted
                events.append((t, ctx.get(phy.ras_n), ctx.get(phy.cas_n),
                               ctx.get(phy.we_n), ctx.get(phy.ba), ctx.get(phy.a)))
            ck_prev = ck
        assert len(events) == 1, f"expected 1 command latch, got {events}"
        _, ras_n, cas_n, we_n, ba, a = events[0]
        assert (ras_n, cas_n, we_n) == (0, 1, 1), "not an ACT"
        assert ba == 0x5 and a == 0x123

    run(m, [tb])


def test_ck_period():
    """CK must run at 4x the sys frequency with 50% duty."""
    m, phy = make_phy()

    async def tb(ctx):
        for _ in range(4):
            await ctx.tick()
        # Count CK posedges over 8 sys cycles.
        edges = 0
        ck_prev = ctx.get(phy.ck)
        for _ in range(8*16):
            await ctx.tick("sys16x")
            ck = ctx.get(phy.ck)
            if ck and not ck_prev:
                edges += 1
            ck_prev = ck
        assert edges == 8*4, f"expected 32 CK posedges, got {edges}"

    run(m, [tb])


def test_write_burst_waveform():
    """A write must produce a DQS preamble, 8 toggling half-cycles and DQ beats aligned to DQS."""
    m, phy = make_phy()
    dfi = phy.dfi
    wrphase = phy.settings.wrphase
    beats = [0x1000 + i for i in range(8)]

    async def tb(ctx):
        for _ in range(4):
            await ctx.tick()
        # wrdata_en on wrphase; wrdata presented write_latency (=1) cycles later.
        ctx.set(dfi.phases[wrphase].wrdata_en, 1)
        await ctx.tick()
        ctx.set(dfi.phases[wrphase].wrdata_en, 0)
        for p in range(4):
            word = beats[2*p] | (beats[2*p+1] << 16)
            ctx.set(dfi.phases[p].wrdata, word)
            ctx.set(dfi.phases[p].wrdata_mask, 0)

        # Record DQS/DQ at sys16x granularity for 4 sys cycles, starting in the
        # wrdata cycle (the burst starts ~1 sys cycle after the wrdata capture).
        trace = []
        for t in range(4*16):
            await ctx.tick("sys16x")
            if t == 15:  # wrdata cycle over
                for p in range(4):
                    ctx.set(dfi.phases[p].wrdata, 0)
            trace.append((ctx.get(phy.dqs_oe), ctx.get(phy.dqs_o),
                          ctx.get(phy.dq_oe), ctx.get(phy.dq_o)))

        # DQS rising edges while output enabled.
        rising = [t for t in range(1, len(trace))
                  if trace[t][0] and trace[t][1] and not trace[t-1][1]]
        assert len(rising) == 4, f"expected 4 DQS rising edges, got {rising}"
        deltas = [b - a for a, b in zip(rising, rising[1:])]
        assert all(d == 4 for d in deltas), f"DQS not toggling at CK rate: {rising}"
        # Preamble: DQS low and driven for 4 ticks before the first rising edge.
        for t in range(rising[0]-4, rising[0]):
            assert trace[t][0] == 1 and trace[t][1] == 0, f"no preamble at tick {t}"
        # DQ beats center-aligned: at each DQS edge (rising +0/falling +2), DQ == beat.
        for i in range(8):
            t = rising[0] + 2*i
            assert trace[t][2] == 1, f"DQ not driven at beat {i}"
            assert trace[t][3] == beats[i], \
                f"beat {i}: dq={trace[t][3]:#x} != {beats[i]:#x}"

    run(m, [tb])
