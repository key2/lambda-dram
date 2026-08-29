#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM initialization test: run the DDR3 init sequence through the DFIInjector CSRs,
then switch to hardware control and do normal traffic."""

from amaranth.hdl import *
from amaranth.sim import Simulator

from lambda_dram.init import (get_sdram_phy_init_sequence, format_mr0_ddr3, format_mr1_ddr3,
                              format_mr2_ddr3, DFII_CONTROL_SEL)

from helpers import (TinyDDR3, make_core, nport_write, nport_read, make_dfi_sniffer,
                     csr_write, csr_addr, run_init_sequence)


def test_mr_encodings():
    # Cross-checked against LiteDRAM/JEDEC: DDR3-800 CL=6, CWL=5, WR=8.
    mr0 = format_mr0_ddr3(bl=8, cl=6, wr=8, dll_reset=1)
    assert mr0 & 0b11 == 0b00              # BL8
    assert (mr0 >> 4) & 0b111 == 0b010     # CL6 upper bits
    assert (mr0 >> 2) & 1 == 0             # CL6 LSB
    assert (mr0 >> 8) & 1 == 1             # DLL reset
    assert (mr0 >> 9) & 0b111 == 0b100     # WR=8
    mr2 = format_mr2_ddr3(cwl=5, rtt_wr=1)
    assert (mr2 >> 3) & 0b111 == 0         # CWL=5
    assert (mr2 >> 9) & 0b11 == 1          # RTT_WR 60ohm
    mr1 = format_mr1_ddr3(ron=1, rtt_nom=1)
    assert (mr1 >> 1) & 1 == 1             # RON 34ohm bit0
    assert (mr1 >> 2) & 1 == 1             # RTT_NOM 60ohm bit0


def test_ddr3_init_then_traffic():
    m, core, phy, port, module = None, None, None, None, None
    from helpers import make_core
    m, core, phy, port, module = make_core(with_dfii=True)

    init_sequence, mr1 = get_sdram_phy_init_sequence(
        phy.settings, module.timing_settings)

    log  = []
    stop = {"stop": False}

    async def tb(ctx):
        # Run the initialization sequence through the CSRs (software control).
        await run_init_sequence(ctx, core.bus, init_sequence, us_cycles=2)
        # Back to hardware control.
        await csr_write(ctx, core.bus, csr_addr(core.bus, "control"), DFII_CONTROL_SEL)
        # Normal traffic.
        data = 0xC0FFEE00_12345678_9ABCDEF0_0BADF00D
        await nport_write(ctx, port, 0x7, data)
        rdata = await nport_read(ctx, port, 0x7)
        assert rdata == data
        stop["stop"] = True

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(make_dfi_sniffer(core.controller.dfi, log, stop), background=True)
    # Sniff the PHY-side DFI too (after the injector mux).
    phy_log = []
    sim.add_testbench(make_dfi_sniffer(phy.dfi, phy_log, stop), background=True)
    sim.add_testbench(tb)
    sim.run()

    # The controller-side DFI never sees the init commands (they are injected after it)...
    # but the PHY-side DFI must have seen 4 MRS loads and one ZQ calibration.
    mrs_cmds = [c for c in phy_log if c.name == "MRS"]
    assert len(mrs_cmds) == 4, f"expected 4 MRS, got {mrs_cmds}"
    assert sorted(c.bank for c in mrs_cmds) == [0, 1, 2, 3]
    zq_cmds = [c for c in phy_log if c.name == "ZQC"]
    assert len(zq_cmds) == 1, f"expected 1 ZQC, got {zq_cmds}"
    # And normal traffic afterwards.
    assert any(c.name == "WR" for c in phy_log)
    assert any(c.name == "RD" for c in phy_log)
