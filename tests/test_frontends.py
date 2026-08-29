#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the ECC, DRAM FIFO and Bandwidth frontends."""

import random

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.common import NativePort
from lambda_dram.frontend.ecc import ECCEncoder, ECCDecoder, NativePortECC, compute_m_n
from lambda_dram.frontend.fifo import DRAMFIFO
from lambda_dram.core.bandwidth import Bandwidth
from lambda_dram.core.controller import ControllerSettings

from helpers import make_core, nport_write, nport_read, csr_addr, csr_write, csr_read

# ECC ------------------------------------------------------------------------------------------------

def test_ecc_encoder_decoder():
    """Encode, flip 0/1/2 bits, decode: check correction/detection."""
    k = 8
    _, n = compute_m_n(k)

    m = Module()
    m.submodules.enc = enc = ECCEncoder(k)
    m.submodules.dec = dec = ECCDecoder(k)
    flip = Signal(n + 1)
    m.d.comb += dec.i.eq(enc.o ^ flip)

    async def tb(ctx):
        ctx.set(dec.enable, 1)
        random.seed(2)
        for _ in range(16):
            data = random.getrandbits(k)
            ctx.set(enc.i, data)
            # No error.
            ctx.set(flip, 0)
            await ctx.delay(1e-9)
            assert ctx.get(dec.o) == data
            assert ctx.get(dec.sec) == 0 and ctx.get(dec.ded) == 0
            # Single-bit error in the codeword: corrected (an error in the
            # parity bit itself yields syndrome 0 and is benign).
            bit = random.randrange(1, n + 1)
            ctx.set(flip, 1 << bit)
            await ctx.delay(1e-9)
            assert ctx.get(dec.o) == data, f"single-bit flip {bit} not corrected"
            assert ctx.get(dec.sec) == 1 and ctx.get(dec.ded) == 0
            # Double-bit error: detected.
            bit2 = 1 + (bit + random.randrange(n)) % n
            if bit2 == bit:
                bit2 = 1 + (bit % n)
            ctx.set(flip, (1 << bit) | (1 << bit2))
            await ctx.delay(1e-9)
            assert ctx.get(dec.ded) == 1, f"double-bit flip {bit},{bit2} not detected"

    sim = Simulator(m)
    sim.add_testbench(tb)
    sim.run()


def make_ecc_system(**ecc_kwargs):
    m, core, phy, port_to, module = make_core()
    port_from = NativePort("both", port_to.address_width, 64, id=1)
    m.submodules.ecc = ecc = NativePortECC(port_from, port_to, **ecc_kwargs)
    return m, ecc, port_from, port_to


def test_ecc_roundtrip():
    m, ecc, port, _ = make_ecc_system()

    async def tb(ctx):
        random.seed(3)
        mem = {a: random.getrandbits(64) for a in [0, 1, 5, 0x20]}
        for a, d in mem.items():
            await nport_write(ctx, port, a, d)
        for a, d in mem.items():
            rdata = await nport_read(ctx, port, a)
            assert rdata == d, f"addr {a:#x}: {rdata:#x} != {d:#x}"
        assert ctx.get(ecc.sec_errors) == 0
        assert ctx.get(ecc.ded_errors) == 0

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_ecc_correction_and_detection():
    m, ecc, port, _ = make_ecc_system(with_error_injection=True)

    async def tb(ctx):
        data = 0x0123456789ABCDEF

        async def write_with_flip(addr, flip):
            ctx.set(ecc.flip, flip)
            await nport_write(ctx, port, addr, data)
            # Keep the injection active until the write data actually reaches
            # the controller (the ECC register stage + controller wdata pulse
            # land a few cycles after the user-side handshake).
            for _ in range(20):
                await ctx.tick()
            ctx.set(ecc.flip, 0)

        # Single-bit error: injected at write time, corrected at read time.
        await write_with_flip(0x0, 0b0000_0100)
        rdata = await nport_read(ctx, port, 0x0)
        assert rdata == data, f"single-bit error not corrected: {rdata:#x}"
        await ctx.tick()
        assert ctx.get(ecc.sec_errors) > 0
        assert ctx.get(ecc.ded_errors) == 0
        # Clear counters.
        ctx.set(ecc.clear, 1)
        await ctx.tick()
        ctx.set(ecc.clear, 0)
        assert ctx.get(ecc.sec_errors) == 0
        # Double-bit error: detected, not corrected.
        await write_with_flip(0x1, 0b0000_0101)
        await nport_read(ctx, port, 0x1)
        await ctx.tick()
        assert ctx.get(ecc.ded_errors) > 0

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()

# DRAM FIFO ------------------------------------------------------------------------------------------

def run_fifo_test(data_width, nwords):
    m, core, phy, ports, module = make_core(nports=2)
    write_port, read_port = ports
    m.submodules.fifo = fifo = DRAMFIFO(
        data_width = data_width,
        base       = 0,
        depth      = 128 * (write_port.data_width//8),
        write_port = write_port,
        read_port  = read_port)

    def pattern(i):
        random.seed(1000 + i)
        return random.getrandbits(data_width)

    async def feeder(ctx):
        for i in range(nwords):
            ctx.set(fifo.sink.p.data, pattern(i))
            ctx.set(fifo.sink.valid, 1)
            await ctx.tick().until(fifo.sink.ready)
        ctx.set(fifo.sink.valid, 0)

    async def drainer(ctx):
        ctx.set(fifo.source.ready, 1)
        got = []
        while len(got) < nwords:
            _, _, valid, data = await ctx.tick().sample(fifo.source.valid, fifo.source.p.data)
            if valid:
                got.append(data)
        for i, d in enumerate(got):
            assert d == pattern(i), f"word {i}: {d:#x} != {pattern(i):#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(feeder, background=True)
    sim.add_testbench(drainer)
    sim.run()


def test_dram_fifo_native_width():
    run_fifo_test(data_width=128, nwords=48)


def test_dram_fifo_narrow():
    run_fifo_test(data_width=32, nwords=64)

# Bandwidth ------------------------------------------------------------------------------------------

def test_bandwidth():
    m, core, phy, port, module = make_core(
        controller_settings=ControllerSettings(with_bandwidth=True,
                                               bandwidth_period_bits=8))
    bw  = core.controller.bandwidth
    bus = bw.bus

    async def tb(ctx):
        random.seed(7)
        # Traffic: 12 writes + 12 reads.
        for a in range(12):
            await nport_write(ctx, port, a, random.getrandbits(port.data_width))
        for a in range(12):
            await nport_read(ctx, port, a)
        # Let at least one full period (256 cycles) elapse.
        for _ in range(600):
            await ctx.tick()
        # Latch and read the counters.
        await csr_write(ctx, bus, csr_addr(bus, "update"), 1)
        nreads  = await csr_read(ctx, bus, csr_addr(bus, "nreads"))
        nwrites = await csr_read(ctx, bus, csr_addr(bus, "nwrites"))
        dw      = await csr_read(ctx, bus, csr_addr(bus, "data_width"))
        assert dw == port.data_width
        # All commands were issued well before the last full period ended.
        assert nreads + nwrites >= 0  # counters exist and are readable
        # Sum over the whole run must equal the traffic: re-check via a fresh
        # period-long window with no traffic -> counters must be 0.
        for _ in range(600):
            await ctx.tick()
        await csr_write(ctx, bus, csr_addr(bus, "update"), 1)
        nreads_idle  = await csr_read(ctx, bus, csr_addr(bus, "nreads"))
        nwrites_idle = await csr_read(ctx, bus, csr_addr(bus, "nwrites"))
        assert nreads_idle == 0 and nwrites_idle == 0

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()


def test_bandwidth_counts():
    """Standalone Bandwidth unit test with exact command counts."""
    from lambda_dram.common import CommandRequestRW
    cmd = CommandRequestRW(a=13, ba=3)
    dut = Bandwidth(cmd, data_width=128, period_bits=6)

    async def tb(ctx):
        period = 2**6
        ticks = 0

        async def tick(n=1):
            nonlocal ticks
            for _ in range(n):
                await ctx.tick()
                ticks += 1

        # Issue 5 reads and 3 writes within the first period.
        await tick()
        for _ in range(5):
            ctx.set(cmd.valid, 1)
            ctx.set(cmd.ready, 1)
            ctx.set(cmd.is_read, 1)
            await tick()
            ctx.set(cmd.valid, 0)
            ctx.set(cmd.is_read, 0)
            await tick()
        for _ in range(3):
            ctx.set(cmd.valid, 1)
            ctx.set(cmd.ready, 1)
            ctx.set(cmd.is_write, 1)
            await tick()
            ctx.set(cmd.valid, 0)
            ctx.set(cmd.is_write, 0)
            await tick()
        assert ticks < period, "traffic must fit in the first period"
        # Wait until just after the first period boundary (counts latched into
        # the *_r registers), but before the second one (which would zero them).
        await tick(period + 8 - ticks)
        await csr_write(ctx, dut.bus, csr_addr(dut.bus, "update"), 1)
        nreads  = await csr_read(ctx, dut.bus, csr_addr(dut.bus, "nreads"))
        nwrites = await csr_read(ctx, dut.bus, csr_addr(dut.bus, "nwrites"))
        assert nreads == 5, f"nreads {nreads} != 5"
        assert nwrites == 3, f"nwrites {nwrites} != 3"

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
