#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the DFI Injector (CSR-driven DFI control)."""

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.dfii import DFIInjector


ADDRESSBITS = 13
BANKBITS    = 3
NRANKS      = 1
DATABITS    = 32
NPHASES     = 4


def csr_addr(dut, path):
    """Resolve a register path to its word address in the injector's memory map."""
    def flatten(p):
        parts = []
        for elem in p:
            if isinstance(elem, tuple):
                parts += [str(x) for x in elem]
            else:
                parts.append(str(elem))
        return "__".join(parts)

    for info in dut.bus.memory_map.all_resources():
        if flatten(info.path) == path:
            return info.start
    names = [flatten(info.path) for info in dut.bus.memory_map.all_resources()]
    raise KeyError(f"{path} not found in {names}")


async def csr_write(ctx, bus, addr, value, width=32):
    """Write a value over the CSR bus (addresses are in data-bus-width word units)."""
    for i in range((width + 31)//32):
        word = (value >> (32*i)) & 0xFFFFFFFF
        ctx.set(bus.addr, addr + i)
        ctx.set(bus.w_stb, 1)
        ctx.set(bus.w_data, word)
        await ctx.tick()
    ctx.set(bus.w_stb, 0)
    await ctx.tick()


async def csr_read(ctx, bus, addr, width=32):
    value = 0
    for i in range((width + 31)//32):
        ctx.set(bus.addr, addr + i)
        ctx.set(bus.r_stb, 1)
        await ctx.tick()
        ctx.set(bus.r_stb, 0)
        await ctx.tick()
        value |= ctx.get(bus.r_data) << (32*i)
    return value


def test_dfii_software_control():
    dut = DFIInjector(ADDRESSBITS, BANKBITS, NRANKS, DATABITS, NPHASES)

    control_addr = csr_addr(dut, "control")
    p0_command       = csr_addr(dut, "pi0__command")
    p0_command_issue = csr_addr(dut, "pi0__command_issue")
    p0_address       = csr_addr(dut, "pi0__address")
    p0_baddress      = csr_addr(dut, "pi0__baddress")

    async def tb(ctx):
        p0 = dut.master.phases[0]
        # Default: hardware control (sel=1); slave DFI (idle) is forwarded: cs_n deasserted.
        await ctx.tick()
        assert ctx.get(p0.cs_n) == 1
        assert ctx.get(p0.cas_n) == 1

        # Switch to software control, cke=1, odt=1, reset_n=1.
        await csr_write(ctx, dut.bus, control_addr, 0b1110)  # sel=0, cke=1, odt=1, reset_n=1
        assert ctx.get(p0.cke) == 1
        assert ctx.get(p0.reset_n) == 1
        assert ctx.get(p0.cs_n) == 1  # no command issued

        # Program an Activate-like command: cs=1, ras=1 (bits: cs=0, we=1, cas=2, ras=3).
        await csr_write(ctx, dut.bus, p0_address, 0x155)
        await csr_write(ctx, dut.bus, p0_baddress, 0x3)
        await csr_write(ctx, dut.bus, p0_command, (1 << 0) | (1 << 3))  # cs | ras

        # Nothing issued yet.
        assert ctx.get(p0.cs_n) == 1
        assert ctx.get(p0.address) == 0x155
        assert ctx.get(p0.bank) == 0x3

        # Issue: during the issue strobe, cs_n/ras_n must be asserted (low).
        ctx.set(dut.bus.addr, p0_command_issue)
        ctx.set(dut.bus.w_stb, 1)
        ctx.set(dut.bus.w_data, 1)
        await ctx.tick()
        ctx.set(dut.bus.w_stb, 0)
        # The bridge commits the write on the following cycle; the command must be
        # asserted on the DFI master for exactly one cycle.
        seen = []
        for _ in range(4):
            _, _, cs_n, ras_n, cas_n, we_n = await ctx.tick().sample(
                p0.cs_n, p0.ras_n, p0.cas_n, p0.we_n)
            seen.append((cs_n, ras_n, cas_n, we_n))
        act_cycles = [s for s in seen if s[0] == 0]
        assert len(act_cycles) == 1, f"expected 1 command cycle, got {seen}"
        cs_n, ras_n, cas_n, we_n = act_cycles[0]
        assert ras_n == 0, "ras_n not asserted during issue"
        assert cas_n == 1
        assert we_n == 1
        # After issue, back to idle.
        assert ctx.get(p0.cs_n) == 1

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
