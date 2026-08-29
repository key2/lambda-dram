#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Elaboration tests for the Gowin GW5A DDR3 PHY (Tang Mega 138K Pro Dock).

The PHY uses Gowin hard primitives and cannot be simulated here; these tests
verify elaboration, DFI/controller integration and Verilog generation.
"""

from amaranth.hdl import *
from amaranth.hdl._ir import Fragment
from amaranth.back import verilog

from lambda_dram.modules import H5TQ4G63EFR
from lambda_dram.core import DRAMCore
from lambda_dram.phy.gw5ddrphy import GW5DDRPHY, GW5DDRPHYPads


def make_top():
    sys_clk_freq = 100e6
    # H5TQ4G63EFR: 4Gb x16 (Tang Mega 138K Pro Dock), 15 row bits -> 15 addr pads.
    module = H5TQ4G63EFR(sys_clk_freq, "1:2")
    pads   = GW5DDRPHYPads(databits=16, addressbits=module.geom_settings.addressbits,
                           bankbits=module.geom_settings.bankbits)
    phy    = GW5DDRPHY(pads, sys_clk_freq=sys_clk_freq)
    core   = DRAMCore(phy, module, sys_clk_freq, with_dfii=True)
    port   = core.crossbar.get_port()

    m = Module()
    m.domains += ClockDomain("sys2x")
    m.domains += ClockDomain("init")
    m.submodules.phy  = phy
    m.submodules.core = core
    return m, phy, core, port, pads


def test_gw5ddrphy_settings():
    _, phy, core, port, _ = make_top()
    s = phy.settings
    assert s.memtype == "DDR3"
    assert s.nphases == 2
    assert s.dfi_databits == 64
    assert (s.cl, s.cwl) == (6, 5)      # DDR3-800 at 100 MHz sys / 1:2
    assert port.data_width == 128       # 64 * 2 phases


def test_gw5ddrphy_elaborates():
    m, phy, core, port, pads = make_top()
    Fragment.get(m, None).prepare()


def test_gw5ddrphy_verilog():
    m, phy, core, port, pads = make_top()
    ports = [port.cmd.valid, port.cmd.ready, pads.a, pads.ba, pads.ras_n, pads.cas_n,
             pads.we_n, pads.cs_n, pads.cke, pads.odt, pads.reset_n, pads.dm,
             pads.dq, *pads.dqs_p, *pads.dqs_n, *pads.clk_p, *pads.clk_n,
             phy.bus.addr, phy.bus.r_data, phy.bus.r_stb, phy.bus.w_data, phy.bus.w_stb]
    out = verilog.convert(m, name="gw5_core", ports=ports)
    # The Gowin primitives must be preserved as blackbox instances.
    for prim in ["DDRDLL", "OSER4", "OSER4_MEM", "IDES4_MEM", "IODELAY", "DQS",
                 "ELVDS_OBUF", "ELVDS_IOBUF", "IOBUF"]:
        assert prim + " " in out or prim + "(" in out, f"missing primitive {prim}"
