#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""cocotb testbench: lambda-dram controller + pin-level DDR2 PHY against the
Micron DDR2 model (512Mb x16).

Runs the packaged DDR2 initialization sequence (EMR2/EMR3/EMR/MR + OCD)
through the DFI injector CSRs, switches to hardware control and does
write/read traffic. The Micron model checks all protocol/timing rules.
"""

import json
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from lambda_dram.init import DFII_CONTROL_SEL, get_ddr2_phy_init_sequence
from lambda_dram.modules import MT47H32M16
from lambda_dram.phy.sim_ddr2 import SimDDR2PHY

PARAMS = json.loads(os.environ["LAMBDA_DRAM_PARAMS"])
CSR    = PARAMS["csr_map"]

CYCLES_PER_US = 100  # 100 MHz sys clock


async def csr_write(dut, addr, value):
    dut.csr_addr.value  = addr
    dut.csr_wdata.value = value
    dut.csr_wstb.value  = 1
    await RisingEdge(dut.clk)
    dut.csr_wstb.value = 0
    await ClockCycles(dut.clk, 2)


async def wait_accept(dut, ready):
    while True:
        await ReadOnly()
        r = int(ready.value)
        await RisingEdge(dut.clk)
        if r:
            return


async def nport_write(dut, addr, data, we=None):
    if we is None:
        we = (1 << 8) - 1
    dut.uc_valid.value = 1
    dut.uc_we.value    = 1
    dut.uc_addr.value  = addr
    await wait_accept(dut, dut.uc_ready)
    dut.uc_valid.value = 0
    dut.uw_valid.value = 1
    dut.uw_data.value  = data
    dut.uw_we.value    = we
    await wait_accept(dut, dut.uw_ready)
    dut.uw_valid.value = 0


async def nport_read(dut, addr):
    dut.uc_valid.value = 1
    dut.uc_we.value    = 0
    dut.uc_addr.value  = addr
    await wait_accept(dut, dut.uc_ready)
    dut.uc_valid.value = 0
    dut.ur_ready.value = 1
    while True:
        await ReadOnly()
        valid = int(dut.ur_valid.value)
        data  = int(dut.ur_data.value)
        await RisingEdge(dut.clk)
        if valid:
            return data


async def init_dram(dut):
    """DDR2 initialization: run the packaged init sequence step by step."""
    module = MT47H32M16(100e6, "1:2")
    phy    = SimDDR2PHY(module, sys_clk_freq=100e6)
    seq, _ = get_ddr2_phy_init_sequence(phy.settings, module.timing_settings)

    # Power-up: CKE low for "200 us" (shortened; warning tolerated).
    await csr_write(dut, CSR["control"], 0)
    await ClockCycles(dut.clk, 30*CYCLES_PER_US)

    for step in seq:
        if step.kind == "control":
            await csr_write(dut, CSR["control"], step.value)
        else:
            await csr_write(dut, CSR["pi0__address"], step.address)
            await csr_write(dut, CSR["pi0__baddress"], step.bank)
            await csr_write(dut, CSR["pi0__command"], step.value)
            await csr_write(dut, CSR["pi0__command_issue"], 1)
            await ClockCycles(dut.clk, 16)  # > tMRD/tRP/tRFC at this clock
        for _ in range(int(step.delay_us*CYCLES_PER_US)):
            await RisingEdge(dut.clk)

    # tDLLK (200 tCK) margin, then hand over to the controller.
    await ClockCycles(dut.clk, 2*CYCLES_PER_US)
    await csr_write(dut, CSR["control"], DFII_CONTROL_SEL)


@cocotb.test()
async def test_init_and_traffic(dut):
    random.seed(4321)
    dw = PARAMS["data_width"]

    for name in ["csr_addr", "csr_wdata", "csr_wstb", "csr_rstb",
                 "uc_valid", "uc_we", "uc_addr",
                 "uw_valid", "uw_data", "uw_we", "ur_ready"]:
        getattr(dut, name).value = 0

    dut.rst.value = 1
    cocotb.start_soon(Clock(dut.clk, 10000, unit="ps").start())
    await ClockCycles(dut.clk, 10)
    dut.rst.value = 0
    await ClockCycles(dut.clk, 10)

    await init_dram(dut)
    await ClockCycles(dut.clk, 100)

    # Single write/read roundtrip.
    data0 = random.getrandbits(dw)
    await nport_write(dut, 0x0, data0)
    rdata = await nport_read(dut, 0x0)
    assert rdata == data0, f"single: {rdata:#x} != {data0:#x}"

    # Sequential burst (same row).
    seq = {a: random.getrandbits(dw) for a in range(8, 16)}
    for a, d in seq.items():
        await nport_write(dut, a, d)
    for a, d in seq.items():
        rdata = await nport_read(dut, a)
        assert rdata == d, f"seq {a:#x}: {rdata:#x} != {d:#x}"

    # Cross bank/row traffic.
    far = {0x101: random.getrandbits(dw),
           0x2003: random.getrandbits(dw),
           0x40005: random.getrandbits(dw)}
    for a, d in far.items():
        await nport_write(dut, a, d)
    for a, d in far.items():
        rdata = await nport_read(dut, a)
        assert rdata == d, f"far {a:#x}: {rdata:#x} != {d:#x}"

    # Masked write (byte enables).
    base = seq[8]
    part = random.getrandbits(dw)
    we   = 0b0011_0110
    await nport_write(dut, 0x8, part, we=we)
    expected = base
    for lane in range(8):
        if (we >> lane) & 1:
            mask = 0xFF << (8*lane)
            expected = (expected & ~mask) | (part & mask)
    rdata = await nport_read(dut, 0x8)
    assert rdata == expected, f"masked: {rdata:#x} != {expected:#x}"

    # Ride through several refresh periods and check retention.
    await ClockCycles(dut.clk, 30*CYCLES_PER_US)
    rdata = await nport_read(dut, 0x0)
    assert rdata == data0, "data lost after refresh"
    for a, d in far.items():
        rdata = await nport_read(dut, a)
        assert rdata == d, f"far {a:#x} lost after refresh"

    dut._log.info("MICRON_TB_PASS")
