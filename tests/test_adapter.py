#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the NativePort adapters (width converters, CDC)."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator

from helpers import make_core, nport_write, nport_read


def pattern(i, width):
    random.seed(i)
    return random.getrandbits(width)


def run_port_sim(m, tb, extra_clocks=()):
    sim = Simulator(m)
    sim.add_clock(1e-8)
    for domain, period in extra_clocks:
        sim.add_clock(period, domain=domain)
    sim.add_testbench(tb)
    sim.run()


def test_down_converter():
    """User port wider than controller port (256 -> 128)."""
    from helpers import TinyDDR3
    from lambda_dram.phy.model import SDRAMPHYModel
    from lambda_dram.core import DRAMCore

    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port(data_width=256)
    assert port.data_width == 256

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core

    async def tb(ctx):
        for a in [0, 1, 5, 0x30]:
            await nport_write(ctx, port, a, pattern(a, 256))
        for a in [0, 1, 5, 0x30]:
            rdata = await nport_read(ctx, port, a)
            assert rdata == pattern(a, 256), f"addr {a:#x} mismatch"

    run_port_sim(m, tb)


def test_up_converter():
    """User port narrower than controller port (32 -> 128)."""
    from helpers import TinyDDR3
    from lambda_dram.phy.model import SDRAMPHYModel
    from lambda_dram.core import DRAMCore

    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port(data_width=32)
    assert port.data_width == 32

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core

    async def tb(ctx):
        # Single accesses (partial groups, flushed via cmd.last).
        for a in [0, 1, 2, 3, 9, 0x41]:
            await nport_write(ctx, port, a, pattern(a, 32))
        for a in [0, 1, 2, 3, 9, 0x41]:
            rdata = await nport_read(ctx, port, a)
            assert rdata == pattern(a, 32), \
                f"addr {a:#x}: {rdata:#x} != {pattern(a, 32):#x}"
        # Grouped burst: 4 consecutive narrow writes merged into one wide write.
        base = 0x80
        for i in range(4):
            await nport_write(ctx, port, base + i, pattern(100 + i, 32), last=(i == 3))
        # Grouped burst read: commands must be issued back-to-back (the converter
        # groups them); read data is collected afterwards.
        for i in range(4):
            ctx.set(port.cmd.p.addr, base + i)
            ctx.set(port.cmd.p.we, 0)
            ctx.set(port.cmd.p.last, 1 if i == 3 else 0)
            ctx.set(port.cmd.valid, 1)
            await ctx.tick().until(port.cmd.ready)
        ctx.set(port.cmd.valid, 0)
        ctx.set(port.rdata.ready, 1)
        collected = []
        while len(collected) < 4:
            _, _, valid, rdata = await ctx.tick().sample(port.rdata.valid, port.rdata.p.data)
            if valid:
                collected.append(rdata)
        for i, rdata in enumerate(collected):
            assert rdata == pattern(100 + i, 32), f"burst read {i} mismatch"

    run_port_sim(m, tb)


def test_port_cdc():
    """User port in a slower asynchronous clock domain."""
    from helpers import TinyDDR3
    from lambda_dram.phy.model import SDRAMPHYModel
    from lambda_dram.core import DRAMCore

    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port(clock_domain="user")

    m = Module()
    m.domains += ClockDomain("user")
    m.submodules.phy  = phy
    m.submodules.core = core

    async def tb(ctx):
        for a in [0, 3, 0x20]:
            await nport_write(ctx, port, a, pattern(a, 128), domain="user")
        for a in [0, 3, 0x20]:
            rdata = await nport_read(ctx, port, a, domain="user")
            assert rdata == pattern(a, 128), f"addr {a:#x} mismatch"

    run_port_sim(m, tb, extra_clocks=[("user", 2.7e-8)])


def test_cdc_plus_width():
    """CDC and width conversion combined (32-bit user port in async domain)."""
    from helpers import TinyDDR3
    from lambda_dram.phy.model import SDRAMPHYModel
    from lambda_dram.core import DRAMCore

    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port(data_width=32, clock_domain="user")

    m = Module()
    m.domains += ClockDomain("user")
    m.submodules.phy  = phy
    m.submodules.core = core

    async def tb(ctx):
        for a in [0, 1, 7]:
            await nport_write(ctx, port, a, pattern(a, 32), domain="user")
        for a in [0, 1, 7]:
            rdata = await nport_read(ctx, port, a, domain="user")
            assert rdata == pattern(a, 32), f"addr {a:#x} mismatch"

    run_port_sim(m, tb, extra_clocks=[("user", 1.6e-8)])
