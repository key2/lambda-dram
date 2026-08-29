#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the Wishbone frontend."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator
from amaranth.utils import exact_log2

from amaranth_soc import wishbone

from lambda_dram.frontend.wishbone import Wishbone2Native

from helpers import make_core


def make_wb_system(wb_data_width=32, features=frozenset()):
    m, core, phy, port, module = make_core()
    ratio = port.data_width // wb_data_width
    wb = wishbone.Interface(
        addr_width  = port.address_width + exact_log2(ratio),
        data_width  = wb_data_width,
        granularity = 8,
        features    = features,
        path        = ("wb",))
    m.submodules.bridge = Wishbone2Native(wb, port)
    return m, wb, port, module


async def wb_write(ctx, wb, adr, data, sel=None):
    if sel is None:
        sel = 2**len(wb.sel) - 1
    ctx.set(wb.cyc, 1)
    ctx.set(wb.stb, 1)
    ctx.set(wb.we, 1)
    ctx.set(wb.adr, adr)
    ctx.set(wb.dat_w, data)
    ctx.set(wb.sel, sel)
    await ctx.tick().until(wb.ack)
    ctx.set(wb.cyc, 0)
    ctx.set(wb.stb, 0)


async def wb_read(ctx, wb, adr):
    ctx.set(wb.cyc, 1)
    ctx.set(wb.stb, 1)
    ctx.set(wb.we, 0)
    ctx.set(wb.adr, adr)
    data, = await ctx.tick().sample(wb.dat_r).until(wb.ack)
    ctx.set(wb.cyc, 0)
    ctx.set(wb.stb, 0)
    return data


def test_wishbone_write_read():
    m, wb, port, module = make_wb_system()
    dw = len(wb.dat_w)

    async def tb(ctx):
        random.seed(7)
        mem = {}
        # Adjacent narrow words (same native word) and distant ones (other banks/rows).
        for a in [0, 1, 2, 3, 4, 0x40, 0x1003, 0x4005]:
            mem[a] = random.getrandbits(dw)
            await wb_write(ctx, wb, a, mem[a])
        for a, expected in mem.items():
            data = await wb_read(ctx, wb, a)
            assert data == expected, f"adr {a:#x}: {data:#x} != {expected:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_wishbone_sel_write():
    m, wb, port, module = make_wb_system()
    dw = len(wb.dat_w)

    async def tb(ctx):
        full = int("A5" * (dw//8), 16)
        await wb_write(ctx, wb, 5, full)
        # Byte-select write on lanes 1 and 2.
        new = int("3C" * (dw//8), 16)
        await wb_write(ctx, wb, 5, new, sel=(1 << 1) | (1 << 2))
        expected = full
        for lane in (1, 2):
            mask = 0xFF << (8*lane)
            expected = (expected & ~mask) | (new & mask)
        data = await wb_read(ctx, wb, 5)
        assert data == expected, f"{data:#x} != {expected:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_wishbone_burst_merge():
    """CTI incrementing bursts on a narrow bus must be merged into single native
    transactions (writes) and served from the read cache (reads)."""
    from lambda_dram.frontend.wishbone import CTI_BURST_INCREMENTING

    m, wb, port, module = make_wb_system(wb_data_width=32, features={"cti"})
    dw = len(wb.dat_w)
    ratio = port.data_width // dw
    stop = {"stop": False}
    cmd_count = {"n": 0}

    async def cmd_counter(ctx):
        while not stop["stop"]:
            _, _, valid, ready = await ctx.tick().sample(port.cmd.valid, port.cmd.ready)
            if valid and ready:
                cmd_count["n"] += 1

    async def tb(ctx):
        random.seed(21)
        base = 0x40  # aligned to a native word (ratio 4)
        datas = [random.getrandbits(dw) for _ in range(ratio)]
        # Incrementing write burst covering exactly one native word.
        for i, d in enumerate(datas):
            ctx.set(wb.cyc, 1)
            ctx.set(wb.stb, 1)
            ctx.set(wb.we, 1)
            ctx.set(wb.adr, base + i)
            ctx.set(wb.dat_w, d)
            ctx.set(wb.sel, 2**len(wb.sel) - 1)
            ctx.set(wb.cti, CTI_BURST_INCREMENTING if i < ratio - 1 else 0b111)
            await ctx.tick().until(wb.ack)
            ctx.set(wb.stb, 0)
            await ctx.tick()
        ctx.set(wb.cyc, 0)
        # Wait for the pending native write to drain.
        for _ in range(64):
            await ctx.tick()
        writes = cmd_count["n"]
        assert writes == 1, f"expected 1 merged native write, got {writes}"

        # Incrementing read burst over the same word: 1 native read + cache hits.
        rdatas = []
        for i in range(ratio):
            ctx.set(wb.cyc, 1)
            ctx.set(wb.stb, 1)
            ctx.set(wb.we, 0)
            ctx.set(wb.adr, base + i)
            ctx.set(wb.cti, CTI_BURST_INCREMENTING if i < ratio - 1 else 0b111)
            data, = await ctx.tick().sample(wb.dat_r).until(wb.ack)
            rdatas.append(data)
            ctx.set(wb.stb, 0)
            await ctx.tick()
        ctx.set(wb.cyc, 0)
        assert rdatas == datas, "burst readback mismatch"
        reads = cmd_count["n"] - writes
        assert reads == 1, f"expected 1 native read (cache hits after), got {reads}"
        stop["stop"] = True

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(cmd_counter, background=True)
    sim.add_testbench(tb)
    sim.run()


def test_wishbone_over_upconverter():
    """Bridge attached to a width-converted (narrow) crossbar port: reads must
    complete (regression: cmd.last must be driven or the UpConverter waits for
    more burst beats forever)."""
    from helpers import TinyDDR3
    from lambda_dram.phy.model import SDRAMPHYModel
    from lambda_dram.core import DRAMCore

    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port(data_width=32)  # UpConverter beneath
    wb = wishbone.Interface(
        addr_width  = port.address_width,
        data_width  = 32,
        granularity = 8,
        path        = ("wb",))
    m = Module()
    m.submodules.phy    = phy
    m.submodules.core   = core
    m.submodules.bridge = Wishbone2Native(wb, port)

    async def tb(ctx):
        random.seed(5)
        mem = {a: random.getrandbits(32) for a in [0, 1, 5, 0x20]}
        for a, d in mem.items():
            await wb_write(ctx, wb, a, d)
        for a, d in mem.items():
            data = await wb_read(ctx, wb, a)
            assert data == d, f"adr {a:#x}: {data:#x} != {d:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_wishbone_64bit():
    m, wb, port, module = make_wb_system(wb_data_width=64)
    dw = len(wb.dat_w)

    async def tb(ctx):
        random.seed(11)
        mem = {}
        for a in [0, 1, 2, 0x81]:
            mem[a] = random.getrandbits(dw)
            await wb_write(ctx, wb, a, mem[a])
        for a, expected in mem.items():
            data = await wb_read(ctx, wb, a)
            assert data == expected, f"adr {a:#x}: {data:#x} != {expected:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
