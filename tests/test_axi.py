#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the AXI4 frontend."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator
from amaranth.utils import exact_log2

from amaranth_soc.axi.bus import AXI4Interface

from lambda_dram.frontend.axi import AXI2Native, BURST_INCR

from helpers import TinyDDR3, make_core


def pattern(i, width):
    random.seed(i)
    return random.getrandbits(width)


def make_axi_system():
    m, core, phy, port, module = make_core()
    axi = AXI4Interface(
        addr_width = port.address_width + exact_log2(port.data_width//8),
        data_width = port.data_width,
        id_width   = 4,
        path       = ("axi",))
    m.submodules.bridge = AXI2Native(axi, port)
    return m, axi, port, module


async def axi_write_burst(ctx, axi, addr, datas, id_=0):
    """INCR write burst; returns after B response."""
    nbytes = len(axi.wdata)//8
    ctx.set(axi.awaddr, addr)
    ctx.set(axi.awlen, len(datas) - 1)
    ctx.set(axi.awsize, exact_log2(nbytes))
    ctx.set(axi.awburst, BURST_INCR)
    ctx.set(axi.awid, id_)
    ctx.set(axi.awvalid, 1)
    await ctx.tick().until(axi.awready)
    ctx.set(axi.awvalid, 0)
    for i, d in enumerate(datas):
        ctx.set(axi.wdata, d)
        ctx.set(axi.wstrb, 2**len(axi.wstrb) - 1)
        ctx.set(axi.wlast, 1 if i == len(datas) - 1 else 0)
        ctx.set(axi.wvalid, 1)
        await ctx.tick().until(axi.wready)
    ctx.set(axi.wvalid, 0)
    ctx.set(axi.bready, 1)
    bid, = await ctx.tick().sample(axi.bid).until(axi.bvalid)
    ctx.set(axi.bready, 0)
    assert bid == id_, f"B id {bid} != {id_}"


async def axi_read_burst(ctx, axi, addr, length, id_=0):
    """INCR read burst; returns list of data beats."""
    nbytes = len(axi.rdata)//8
    ctx.set(axi.araddr, addr)
    ctx.set(axi.arlen, length - 1)
    ctx.set(axi.arsize, exact_log2(nbytes))
    ctx.set(axi.arburst, BURST_INCR)
    ctx.set(axi.arid, id_)
    ctx.set(axi.arvalid, 1)
    await ctx.tick().until(axi.arready)
    ctx.set(axi.arvalid, 0)
    ctx.set(axi.rready, 1)
    datas = []
    while len(datas) < length:
        _, _, valid, data, last, rid = await ctx.tick().sample(
            axi.rvalid, axi.rdata, axi.rlast, axi.rid)
        if valid:
            datas.append(data)
            assert rid == id_
            if len(datas) == length:
                assert last, "rlast not set on final beat"
    ctx.set(axi.rready, 0)
    return datas


def test_axi_single_write_read():
    m, axi, port, module = make_axi_system()
    dw = port.data_width

    async def tb(ctx):
        data = pattern(1, dw)
        await axi_write_burst(ctx, axi, 0x40, [data], id_=3)
        rdatas = await axi_read_burst(ctx, axi, 0x40, 1, id_=5)
        assert rdatas[0] == data, f"{rdatas[0]:#x} != {data:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_axi_burst_write_read():
    m, axi, port, module = make_axi_system()
    dw = port.data_width
    nbytes = dw//8

    async def tb(ctx):
        base = 0x100
        datas = [pattern(10 + i, dw) for i in range(8)]
        await axi_write_burst(ctx, axi, base, datas, id_=1)
        rdatas = await axi_read_burst(ctx, axi, base, 8, id_=2)
        assert rdatas == datas, "burst mismatch"
        # Second burst at a different row.
        base2 = 0x100 + 0x40*nbytes
        datas2 = [pattern(50 + i, dw) for i in range(4)]
        await axi_write_burst(ctx, axi, base2, datas2)
        rdatas2 = await axi_read_burst(ctx, axi, base2, 4)
        assert rdatas2 == datas2
        # First burst still intact.
        rdatas = await axi_read_burst(ctx, axi, base, 8)
        assert rdatas == datas

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_axi_interleaved():
    m, axi, port, module = make_axi_system()
    dw = port.data_width

    async def tb(ctx):
        random.seed(3)
        mem = {}
        for it in range(12):
            burst_len = random.choice([1, 2, 4])
            addr = random.randrange(0, 64) * (dw//8)
            if random.random() < 0.5 or not mem:
                datas = [random.getrandbits(dw) for _ in range(burst_len)]
                for i, d in enumerate(datas):
                    mem[addr + i*(dw//8)] = d
                await axi_write_burst(ctx, axi, addr, datas, id_=it % 16)
            else:
                # Read from a known-written region.
                known = random.choice(list(mem.keys()))
                rdatas = await axi_read_burst(ctx, axi, known, 1, id_=it % 16)
                assert rdatas[0] == mem[known], f"iter {it}: read mismatch at {known:#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
