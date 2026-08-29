#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""cocotb testbench: lambda-dram controller + pin-level PHY against the Micron DDR3 model.

Performs the real DDR3 power-up/initialization sequence through the DFI
injector CSRs, switches to hardware control, and does write/read traffic.
The Micron model checks all DRAM protocol/timing rules and prints ERROR lines
on violations (checked by the caller in the simulation log).
"""

import json
import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge, Timer

# Single source of truth for the DFII register encodings (PYTHONPATH is set to the
# repo root by sim/run_micron.py).
from lambda_dram.init import (DFII_CONTROL_SEL, DFII_CONTROL_CKE, DFII_CONTROL_ODT,
                              DFII_CONTROL_RESET_N, MODE_REGISTER, ZQ_CALIBRATION)

# Parameters exported by gen_sim_core.py through the environment.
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
    """Wait until a valid/ready handshake completes at a clock edge."""
    while True:
        await ReadOnly()
        r = int(ready.value)
        await RisingEdge(dut.clk)
        if r:
            return


async def nport_write(dut, addr, data, we=None):
    if we is None:
        we = (1 << 16) - 1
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
    """DDR3 power-up + mode-register initialization through the DFII CSRs."""
    control = CSR["control"]

    # Power-up: hold RESET# low with CKE low ("200 us"; shortened, warning tolerated).
    await csr_write(dut, control, 0)
    await ClockCycles(dut.clk, 20*CYCLES_PER_US)

    # Release reset, CKE still low ("500 us"; shortened, warning tolerated).
    await csr_write(dut, control, DFII_CONTROL_ODT | DFII_CONTROL_RESET_N)
    await ClockCycles(dut.clk, 20*CYCLES_PER_US)

    # Bring CKE high (NOP on the command bus), wait tXPR (>= 120 ns).
    await csr_write(dut, control,
                    DFII_CONTROL_CKE | DFII_CONTROL_ODT | DFII_CONTROL_RESET_N)
    await ClockCycles(dut.clk, 2*CYCLES_PER_US)

    async def cmd(a, ba, value):
        await csr_write(dut, CSR["pi0__address"], a)
        await csr_write(dut, CSR["pi0__baddress"], ba)
        await csr_write(dut, CSR["pi0__command"], value)
        await csr_write(dut, CSR["pi0__command_issue"], 1)
        await ClockCycles(dut.clk, 16)  # > tMRD/tMOD

    # Mode registers (values from lambda_dram.init, computed by the runner).
    mrs = PARAMS["mrs"]
    await cmd(mrs["mr2"], 2, MODE_REGISTER)
    await cmd(mrs["mr3"], 3, MODE_REGISTER)
    await cmd(mrs["mr1"], 1, MODE_REGISTER)
    await cmd(mrs["mr0"], 0, MODE_REGISTER)
    await ClockCycles(dut.clk, 2*CYCLES_PER_US)   # tDLLK >= 512 ck
    await cmd(0x0400, 0, ZQ_CALIBRATION)          # ZQCL (A10 set)
    await ClockCycles(dut.clk, 2*CYCLES_PER_US)   # tZQinit >= 512 ck

    # Hand over to the memory controller.
    await csr_write(dut, control, DFII_CONTROL_SEL)


@cocotb.test()
async def test_init_and_traffic(dut):
    random.seed(1234)
    dw = PARAMS["data_width"]

    # Init inputs.
    for name in ["csr_addr", "csr_wdata", "csr_wstb", "csr_rstb",
                 "uc_valid", "uc_we", "uc_addr",
                 "uw_valid", "uw_data", "uw_we", "ur_ready"]:
        getattr(dut, name).value = 0

    # sys clock at 100 MHz (first rising edge at t=0); sys16x is generated in
    # tb_top.v with a 200 ps offset.
    dut.rst.value = 1
    cocotb.start_soon(Clock(dut.clk, 10000, unit="ps").start())

    await ClockCycles(dut.clk, 10)
    dut.rst.value = 0
    await ClockCycles(dut.clk, 10)

    # DRAM initialization.
    await init_dram(dut)
    await ClockCycles(dut.clk, 100)

    # Single write/read roundtrip.
    data0 = random.getrandbits(dw)
    await nport_write(dut, 0x0, data0)
    rdata = await nport_read(dut, 0x0)
    assert rdata == data0, f"single: {rdata:#x} != {data0:#x}"

    # Sequential burst (same row, multiple columns).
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
    we   = 0x00F3
    await nport_write(dut, 0x8, part, we=we)
    expected = base
    for lane in range(16):
        if (we >> lane) & 1:
            mask = 0xFF << (8*lane)
            expected = (expected & ~mask) | (part & mask)
    rdata = await nport_read(dut, 0x8)
    assert rdata == expected, f"masked: {rdata:#x} != {expected:#x}"

    # Ride through several refresh periods (tREFI = 7.8 us) and check retention.
    await ClockCycles(dut.clk, 30*CYCLES_PER_US)
    rdata = await nport_read(dut, 0x0)
    assert rdata == data0, "data lost after refresh"
    for a, d in far.items():
        rdata = await nport_read(dut, a)
        assert rdata == d, f"far {a:#x} lost after refresh"

    dut._log.info("MICRON_TB_PASS")
