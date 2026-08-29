#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for the Tang Mega 138K Pro bring-up SoC fabric.

* Elaboration + Verilog generation with the real GW5DDRPHY (Gowin primitives
  as blackboxes, like tests/test_gw5ddrphy.py).
* Full end-to-end simulation with the DFI-level PHY model: UART byte protocol
  -> bridge -> decoder -> debug/DFII CSRs and DRAM window (init sequence over
  the DFII CSRs, control.sel=1 handover, DRAM write/read).
"""

import sys
import os

from amaranth.hdl import *
from amaranth.hdl._ir import Fragment
from amaranth.back import verilog
from amaranth.sim import Simulator

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "examples"))

from tang_mega_138k_pro_soc import BringupSoC, SOC_ID, DEBUG_BASE, DFII_BASE, \
    PHY_BASE, BANDWIDTH_BASE, DRAM_BASE

from lambda_dram.modules import H5TQ4G63EFR
from lambda_dram.core import DRAMCore, ControllerSettings
from lambda_dram.phy.gw5ddrphy import GW5DDRPHY, GW5DDRPHYPads
from lambda_dram.phy.model import SDRAMPHYModel
from lambda_dram.init import (get_sdram_phy_init_sequence, DFII_CONTROL_SEL,
                              DFII_CONTROL_CKE, DFII_CONTROL_ODT, DFII_CONTROL_RESET_N)

from helpers import TinyDDR3, csr_addr
from test_uartbone import DIVISOR, bridge_read, bridge_write


# Hardware SoC: elaboration / Verilog generation ----------------------------------------------------

def make_hw_soc():
    sys_clk_freq = 100e6
    module = H5TQ4G63EFR(sys_clk_freq, "1:2")
    pads   = GW5DDRPHYPads(databits=16, addressbits=module.geom_settings.addressbits,
                           bankbits=module.geom_settings.bankbits)
    phy    = GW5DDRPHY(pads, sys_clk_freq=sys_clk_freq)
    core   = DRAMCore(phy, module, sys_clk_freq, with_dfii=True, dfii_sel_init=0,
                      controller_settings=ControllerSettings(with_bandwidth=True))
    port   = core.crossbar.get_port()
    soc    = BringupSoC(core, port, phy, divisor=868)

    m = Module()
    m.domains += ClockDomain("sys2x")
    m.domains += ClockDomain("init")
    m.submodules.phy  = phy
    m.submodules.core = core
    m.submodules.soc  = soc
    return m, soc, phy, pads


def test_bringup_soc_elaborates():
    m, soc, phy, pads = make_hw_soc()
    Fragment.get(m, None).prepare()


def test_bringup_soc_memory_map():
    _, soc, _, _ = make_hw_soc()
    regs = soc.dump_csr_map()
    assert regs["debug__id"]["addr"] == DEBUG_BASE + 0x0
    assert regs["dfii__control"]["addr"] == DFII_BASE + 0x0
    assert any(name.startswith("phy__") for name in regs)
    assert regs["phy__dly_sel"]["addr"] == PHY_BASE + 0x0
    assert regs["bandwidth__update"]["addr"] == BANDWIDTH_BASE + 0x0
    assert regs["dram"]["addr"] == DRAM_BASE
    assert regs["dram"]["size"] == 512*1024*1024


def test_bringup_soc_verilog():
    m, soc, phy, pads = make_hw_soc()
    ports = [soc.rx_i, soc.tx_o, pads.a, pads.ba, pads.ras_n, pads.cas_n,
             pads.we_n, pads.cs_n, pads.cke, pads.odt, pads.reset_n, pads.dm,
             pads.dq, *pads.dqs_p, *pads.dqs_n, *pads.clk_p, *pads.clk_n]
    out = verilog.convert(m, name="bringup_soc", ports=ports)
    for prim in ["DDRDLL", "OSER4", "OSER4_MEM", "IDES4_MEM", "IODELAY", "DQS",
                 "ELVDS_OBUF", "ELVDS_IOBUF", "IOBUF"]:
        assert prim + " " in out or prim + "(" in out, f"missing primitive {prim}"


# Simulation SoC: end-to-end over the UART ----------------------------------------------------------

def make_sim_soc():
    clk_freq = 100e6
    module = TinyDDR3(clk_freq, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=clk_freq)
    core   = DRAMCore(phy, module, clk_freq, with_dfii=True, dfii_sel_init=0)
    port   = core.crossbar.get_port()
    soc    = BringupSoC(core, port, phy, divisor=DIVISOR, timeout=None)

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core
    m.submodules.soc  = soc
    return m, soc, core, phy


def test_bringup_soc_sim_end_to_end():
    m, soc, core, phy = make_sim_soc()
    rx, tx = soc.rx_i, soc.tx_o

    csr_map = soc.dump_csr_map()
    debug_map = {name.removeprefix("debug__"): info["addr"]
                 for name, info in csr_map.items() if name.startswith("debug__")}

    def dfii_addr(path):
        return csr_map[f"dfii__{path}"]["addr"]

    init_sequence, _ = get_sdram_phy_init_sequence(phy.settings, core.module.timing_settings)

    async def tb(ctx):
        # 1. Bridge sanity: id + scratch.
        assert await bridge_read(ctx, rx, tx, debug_map["id"]) == SOC_ID
        await bridge_write(ctx, rx, tx, debug_map["scratch"], 0xa5a5a5a5)
        assert await bridge_read(ctx, rx, tx, debug_map["scratch"]) == 0xa5a5a5a5

        # Liveness counter must advance.
        c0 = await bridge_read(ctx, rx, tx, debug_map["cycles"])
        c1 = await bridge_read(ctx, rx, tx, debug_map["cycles"])
        assert c1 > c0

        # 2. Run the DDR3 init sequence through the DFII CSR window (delays
        # shortened: the PHY model does not check timings).
        for step in init_sequence:
            if step.kind == "control":
                await bridge_write(ctx, rx, tx, dfii_addr("control"), step.value)
            else:
                await bridge_write(ctx, rx, tx, dfii_addr("pi0__address"), step.address)
                await bridge_write(ctx, rx, tx, dfii_addr("pi0__baddress"), step.bank)
                await bridge_write(ctx, rx, tx, dfii_addr("pi0__command"), step.value)
                await bridge_write(ctx, rx, tx, dfii_addr("pi0__command_issue"), 1)

        # 3. Hand over to the memory controller.
        await bridge_write(ctx, rx, tx, dfii_addr("control"),
                           DFII_CONTROL_SEL | DFII_CONTROL_CKE | DFII_CONTROL_ODT |
                           DFII_CONTROL_RESET_N)

        # 4. DRAM write/read through the window.
        patterns = [
            (0x0000, 0x01234567), (0x0004, 0x89abcdef),
            (0x0008, 0xdeadbeef), (0x0100, 0xa55a5aa5),
        ]
        for offset, value in patterns:
            await bridge_write(ctx, rx, tx, DRAM_BASE + offset, value)
        for offset, value in patterns:
            assert await bridge_read(ctx, rx, tx, DRAM_BASE + offset) == value, \
                f"DRAM readback mismatch at {offset:#x}"

        # 5. The refresher must have been running since sel=1.
        assert await bridge_read(ctx, rx, tx, debug_map["refresh_count"]) > 0

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
