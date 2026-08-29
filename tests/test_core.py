#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""End-to-end tests: DRAMCore (controller + crossbar) against the DFI-level DRAM model."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator

from helpers import (TinyDDR3, make_core, nport_write, nport_read, make_dfi_sniffer,
                     check_dfi_timings)


def run_core_sim(tb_factory, with_sniffer=False, **kwargs):
    m, core, phy, port, module = make_core(**kwargs)
    sim = Simulator(m)
    sim.add_clock(1e-8)
    log  = []
    stop = {"stop": False}
    if with_sniffer:
        sim.add_testbench(make_dfi_sniffer(core.controller.dfi, log, stop), background=True)
    sim.add_testbench(tb_factory(core, phy, port, module, log, stop))
    sim.run()
    return log, module


def pattern(i, data_width):
    random.seed(i)
    return random.getrandbits(data_width)


def test_write_read_single():
    def tb_factory(core, phy, port, module, log, stop):
        async def tb(ctx):
            data = 0x0123456789ABCDEF_FEDCBA9876543210
            await nport_write(ctx, port, 0x0, data)
            rdata = await nport_read(ctx, port, 0x0)
            assert rdata == data, f"read {rdata:#x} != written {data:#x}"
            stop["stop"] = True
        return tb
    run_core_sim(tb_factory)


def test_write_read_multi_banks_rows():
    """Writes/reads spanning banks and rows: exercises ACT/PRE/auto-precharge paths."""
    naddrs = 32

    def tb_factory(core, phy, port, module, log, stop):
        dw = port.data_width

        async def tb(ctx):
            # Sequential addresses (walk through cols and banks).
            addrs = list(range(naddrs))
            # Add some addresses in distant rows to force precharge/activate.
            addrs += [0x100 + i for i in range(8)]   # different rows
            addrs += [0x1000 + i*17 for i in range(8)]
            for a in addrs:
                await nport_write(ctx, port, a, pattern(a, dw))
            for a in addrs:
                rdata = await nport_read(ctx, port, a)
                assert rdata == pattern(a, dw), \
                    f"addr {a:#x}: read {rdata:#x} != written {pattern(a, dw):#x}"
            # Read again in reverse order.
            for a in reversed(addrs):
                rdata = await nport_read(ctx, port, a)
                assert rdata == pattern(a, dw), f"addr {a:#x} (reverse) mismatch"
            stop["stop"] = True
        return tb

    log, module = run_core_sim(tb_factory, with_sniffer=True)
    # Check DRAM timings on the recorded DFI command stream.
    t = module.timing_settings
    timings = {"tRP": t.tRP, "tRCD": t.tRCD, "tRAS": t.tRAS, "tRFC": t.tRFC,
               "tRC": t.tRC, "tRRD": t.tRRD, "tFAW": t.tFAW}
    violations = check_dfi_timings(log, timings, nphases=4)
    assert not violations, "\n".join(violations[:20])
    # Sanity: we must have seen ACT, RD, WR commands.
    names = {c.name for c in log}
    assert {"ACT", "RD", "WR"} <= names, f"missing commands in {names}"


def test_masked_write():
    def tb_factory(core, phy, port, module, log, stop):
        dw = port.data_width

        async def tb(ctx):
            full = pattern(1, dw)
            await nport_write(ctx, port, 0x10, full)
            # Overwrite only byte lanes 0 and 3.
            partial = pattern(2, dw)
            we = (1 << 0) | (1 << 3)
            await nport_write(ctx, port, 0x10, partial, we=we)
            expected = full
            for lane in (0, 3):
                mask = 0xFF << (8*lane)
                expected = (expected & ~mask) | (partial & mask)
            rdata = await nport_read(ctx, port, 0x10)
            assert rdata == expected, f"read {rdata:#x} != expected {expected:#x}"
            stop["stop"] = True
        return tb
    run_core_sim(tb_factory)


def test_refresh_activity_and_data_retention():
    """Run long enough to span several tREFI periods; check REFs are issued and data survives."""
    def tb_factory(core, phy, port, module, log, stop):
        dw = port.data_width
        trefi = module.timing_settings.tREFI

        async def tb(ctx):
            addrs = [0, 1, 0x40, 0x1001]
            for a in addrs:
                await nport_write(ctx, port, a, pattern(a, dw))
            # Idle across several refresh periods.
            for _ in range(3*trefi):
                await ctx.tick()
            for a in addrs:
                rdata = await nport_read(ctx, port, a)
                assert rdata == pattern(a, dw), f"addr {a:#x} corrupted after refresh"
            stop["stop"] = True
        return tb

    log, module = run_core_sim(tb_factory, with_sniffer=True)
    refs = [c for c in log if c.name == "REF"]
    assert len(refs) >= 3, f"expected >=3 REF commands, got {len(refs)}"
    # Each REF must be preceded by a Precharge-All at least tRP earlier.
    t = module.timing_settings
    for ref in refs:
        pres = [c for c in log if c.name == "PRE" and (c.address >> 10) & 1
                and c.cycle <= ref.cycle - t.tRP]
        assert pres, f"no PRE-all before {ref}"
    # REF spacing ~ tREFI.
    deltas = [b.cycle - a.cycle for a, b in zip(refs, refs[1:])]
    for d in deltas:
        assert d <= t.tREFI + 20, f"refresh interval {d} > tREFI={t.tREFI}"


def test_two_ports_arbitration():
    """Two masters doing concurrent traffic to different regions (crossbar arbitration)."""
    m, core, phy, ports, module = make_core(nports=2)
    port_a, port_b = ports
    dw = port_a.data_width
    done = [False, False]

    def master_tb(port, base, idx):
        async def tb(ctx):
            mem = {}
            for i in range(12):
                a = base + i*3
                mem[a] = pattern(base + i, dw)
                await nport_write(ctx, port, a, mem[a])
            for a, expected in mem.items():
                rdata = await nport_read(ctx, port, a)
                assert rdata == expected, f"port{idx} addr {a:#x} mismatch"
            done[idx] = True
        return tb

    async def waiter(ctx):
        for _ in range(50000):
            await ctx.tick()
            if all(done):
                return
        raise AssertionError("timeout waiting for masters")

    sim = Simulator(m)
    sim.add_clock(1e-8)
    # Different banks/rows for each master.
    sim.add_testbench(master_tb(port_a, 0x0000, 0), background=True)
    sim.add_testbench(master_tb(port_b, 0x2000, 1), background=True)
    sim.add_testbench(waiter)
    sim.run()
    assert all(done)


def test_read_write_interleave():
    """Mixed read/write traffic (exercises RTW/WTR turnaround)."""
    def tb_factory(core, phy, port, module, log, stop):
        dw = port.data_width

        async def tb(ctx):
            mem = {}
            random.seed(42)
            for a in range(16):
                mem[a] = pattern(1000 + a, dw)
                await nport_write(ctx, port, a, mem[a])
            for i in range(64):
                a = random.randrange(16)
                if random.random() < 0.5:
                    mem[a] = random.getrandbits(dw)
                    await nport_write(ctx, port, a, mem[a])
                else:
                    rdata = await nport_read(ctx, port, a)
                    assert rdata == mem[a], f"iter {i} addr {a:#x} mismatch"
            stop["stop"] = True
        return tb
    run_core_sim(tb_factory)
