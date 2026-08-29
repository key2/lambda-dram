#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the UART-to-Wishbone bridge and the Wishbone-to-CSR window."""

from amaranth.hdl import *
from amaranth.sim import Simulator

from amaranth_soc import wishbone, csr

from lambda_dram.frontend.uartbone import UARTWishboneBridge, WishboneCSRWindow

from helpers import csr_addr


DIVISOR = 8


# UART bit-level testbench helpers ------------------------------------------------------------------

async def uart_send_byte(ctx, rx, byte):
    ctx.set(rx, 0)                            # start
    await ctx.tick().repeat(DIVISOR)
    for i in range(8):
        ctx.set(rx, (byte >> i) & 1)          # data, LSB first
        await ctx.tick().repeat(DIVISOR)
    ctx.set(rx, 1)                            # stop
    await ctx.tick().repeat(DIVISOR)


async def uart_send(ctx, rx, data):
    for byte in data:
        await uart_send_byte(ctx, rx, byte)


async def uart_recv_byte(ctx, tx):
    await ctx.tick().until(tx == 0)           # start bit
    await ctx.tick().repeat(DIVISOR // 2)     # move to mid-bit
    value = 0
    for i in range(8):
        await ctx.tick().repeat(DIVISOR)
        value |= ctx.get(tx) << i
    await ctx.tick().repeat(DIVISOR)          # stop bit
    return value


async def uart_recv(ctx, tx, n):
    return bytes([await uart_recv_byte(ctx, tx) for _ in range(n)])


async def bridge_write(ctx, rx, tx, addr, value):
    await uart_send(ctx, rx, b"W" + addr.to_bytes(4, "big") + value.to_bytes(4, "big"))
    resp = await uart_recv(ctx, tx, 1)
    assert resp == b"w", resp


async def bridge_read(ctx, rx, tx, addr):
    await uart_send(ctx, rx, b"R" + addr.to_bytes(4, "big"))
    resp = await uart_recv(ctx, tx, 5)
    assert resp[:1] == b"r", resp
    return int.from_bytes(resp[1:], "big")


# Unit test: bridge against a tiny Wishbone SRAM ----------------------------------------------------

def make_sram_dut(timeout=None):
    m = Module()
    m.submodules.bridge = bridge = UARTWishboneBridge(
        addr_width=30, divisor=DIVISOR, timeout=timeout)
    wb = bridge.wb

    mem = Array([Signal(32, name=f"mem{i}") for i in range(8)])
    ack = Signal()
    # Only addresses below 0x8 words respond (rest exercises the watchdog).
    selected = wb.adr < 8
    m.d.sync += ack.eq(wb.cyc & wb.stb & selected & ~ack)
    m.d.comb += [
        wb.ack.eq(ack),
        wb.dat_r.eq(mem[wb.adr[:3]]),
    ]
    with m.If(ack & wb.we):
        m.d.sync += mem[wb.adr[:3]].eq(wb.dat_w)
    return m, bridge


def test_uartbone_write_read():
    m, bridge = make_sram_dut()

    async def tb(ctx):
        # Resynchronization: garbage bytes must be ignored.
        await uart_send(ctx, bridge.rx_i, b"\x00\xff")
        await bridge_write(ctx, bridge.rx_i, bridge.tx_o, 0x0000_0008, 0x12345678)
        await bridge_write(ctx, bridge.rx_i, bridge.tx_o, 0x0000_000c, 0xdeadc0de)
        assert await bridge_read(ctx, bridge.rx_i, bridge.tx_o, 0x0000_0008) == 0x12345678
        assert await bridge_read(ctx, bridge.rx_i, bridge.tx_o, 0x0000_000c) == 0xdeadc0de
        # Unaligned addresses map to the covering word.
        assert await bridge_read(ctx, bridge.rx_i, bridge.tx_o, 0x0000_000a) == 0x12345678

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_uartbone_timeout():
    m, bridge = make_sram_dut(timeout=64)
    timeouts = []

    async def watch(ctx):
        while True:
            clk, rst, value = await ctx.tick().sample(bridge.bus_timeout)
            if value:
                timeouts.append(1)

    async def tb(ctx):
        # Address 0x20 (word 8) never acks: the watchdog must answer.
        assert await bridge_read(ctx, bridge.rx_i, bridge.tx_o, 0x0000_0020) == 0xDEADDEAD
        # The bridge must still work afterwards.
        await bridge_write(ctx, bridge.rx_i, bridge.tx_o, 0x0000_0004, 0xcafe0001)
        assert await bridge_read(ctx, bridge.rx_i, bridge.tx_o, 0x0000_0004) == 0xcafe0001
        assert len(timeouts) == 1

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_process(watch)
    sim.add_testbench(tb)
    sim.run()


# Integration test: bridge -> decoder -> CSR windows ------------------------------------------------

def make_csr_dut():
    m = Module()

    regs = csr.Builder(addr_width=4, data_width=32)
    id_reg      = regs.add("id", csr.Register(
        {"v": csr.Field(csr.action.R, 32)}, access="r"))
    scratch_reg = regs.add("scratch", csr.Register(
        {"v": csr.Field(csr.action.RW, 32, init=0x5555aaaa)}, access="rw"))
    wide_reg    = regs.add("wide", csr.Register(
        {"v": csr.Field(csr.action.RW, 64)}, access="rw"))
    csr_bridge = csr.Bridge(regs.as_memory_map())
    m.submodules.csr_bridge = csr_bridge
    m.d.comb += id_reg.f.v.r_data.eq(0x4C445233)

    m.submodules.window = window = WishboneCSRWindow(csr_bridge.bus)

    m.submodules.bridge = bridge = UARTWishboneBridge(
        addr_width=30, divisor=DIVISOR, timeout=None)

    decoder = wishbone.Decoder(addr_width=30, data_width=32, granularity=8)
    decoder.add(window.wb, addr=0x0000_1000)
    m.submodules.decoder = decoder

    from amaranth.lib.wiring import connect
    connect(m, bridge.wb, decoder.bus)
    return m, bridge, csr_bridge.bus, wide_reg


def test_uartbone_csr_window():
    m, bridge, csr_bus, wide_reg = make_csr_dut()
    base = 0x0000_1000

    def reg_addr(name):
        return base + 4*csr_addr(csr_bus, name)

    async def tb(ctx):
        rx, tx = bridge.rx_i, bridge.tx_o
        assert await bridge_read(ctx, rx, tx, reg_addr("id")) == 0x4C445233
        assert await bridge_read(ctx, rx, tx, reg_addr("scratch")) == 0x5555aaaa
        await bridge_write(ctx, rx, tx, reg_addr("scratch"), 0x01020304)
        assert await bridge_read(ctx, rx, tx, reg_addr("scratch")) == 0x01020304
        # Multi-word register: written low word first, committed on the last chunk.
        await bridge_write(ctx, rx, tx, reg_addr("wide"),     0x89abcdef)
        await bridge_write(ctx, rx, tx, reg_addr("wide") + 4, 0x01234567)
        assert ctx.get(wide_reg.f.v.data) == 0x0123456789abcdef
        assert await bridge_read(ctx, rx, tx, reg_addr("wide")) == 0x89abcdef
        assert await bridge_read(ctx, rx, tx, reg_addr("wide") + 4) == 0x01234567

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
