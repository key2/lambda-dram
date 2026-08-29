#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""DDR3 bring-up SoC for the Sipeed Tang Mega 138K Pro Dock (GW5AST-138).

Architecture::

  UART 115200 (FT2232 ch B) -> UARTWishboneBridge -> Wishbone decoder:
      0x0000_0000  debug registers (id/status/counters)
      0x0000_1000  DFII CSRs   (DRAM init, software DFI control)
      0x0000_2000  PHY CSRs    (read leveling: dly_sel/rdly/bitslip/burstdet)
      0x0000_3000  bandwidth CSRs
      0x4000_0000  DRAM window (Wishbone2Native on a crossbar port, 512 MiB)

  clk50 -> PLL -> sys2x_i (200 MHz) -> DHCE (init.stop) -> sys2x
        -> CLKDIV/2 (init.reset) -> sync (100 MHz); init domain = clk50.

  GW5DDRPHY (DDR3-800 CL6/CWL5, 1:2) + DRAMCore (DFII, software power-up).

The DRAM must be initialized from the host: see scripts/bringup_tang_mega.py
(init sequence -> read leveling -> control.sel=1 -> memory test).

Build (bitstream in build/tang_mega_138k_pro_soc/soc.fs)::

    GW_SH=$PWD/scripts/gw_sh_wrapper python3 examples/tang_mega_138k_pro_soc.py

    sudo openFPGALoader -b tangmega138k build/tang_mega_138k_pro_soc/soc.fs
"""

import argparse
import json
import os

from amaranth.hdl import (Module, Signal, Elaboratable, ClockDomain, ClockSignal,
                          ResetSignal, Instance, C, Cat, Array, IOBufferInstance)
from amaranth.lib import wiring
from amaranth.lib.cdc import FFSynchronizer, ResetSynchronizer
from amaranth.lib.wiring import connect

from amaranth_soc import csr, wishbone
from amaranth_soc.memory import MemoryMap

from lambda_dram.modules import H5TQ4G63EFR
from lambda_dram.core import DRAMCore, ControllerSettings
from lambda_dram.phy.gw5ddrphy import GW5DDRPHY
from lambda_dram.frontend.wishbone import Wishbone2Native
from lambda_dram.frontend.uartbone import UARTWishboneBridge, WishboneCSRWindow


SOC_ID = 0x4C445233  # "LDR3"

# Bridge address map (byte addresses).
DEBUG_BASE     = 0x0000_0000
DFII_BASE      = 0x0000_1000
PHY_BASE       = 0x0000_2000
BANDWIDTH_BASE = 0x0000_3000
SNOOP_BASE     = 0x0000_4000
DRAM_BASE      = 0x4000_0000


# Debug registers ------------------------------------------------------------------------------

class DebugRegs(Elaboratable):
    """Read-mostly debug/status CSR block.

    Parent drives the input signals; sub-100 MHz/async inputs are synchronized
    here. All registers are 32-bit words.
    """
    def __init__(self, strobes=2):
        self.strobes = strobes

        # Inputs (driven by the parent, "sync" domain unless noted).
        self.pll_locked   = Signal()  # async
        self.init_lock    = Signal()  # "init" domain
        self.init_stop    = Signal()  # "init" domain
        self.init_reset   = Signal()  # "init" domain
        self.datavalid    = Signal(strobes)
        self.refresh_req  = Signal()  # level: refresher cmd.valid & cmd.ready
        self.bus_timeout  = Signal()  # pulse
        self.dfi_cmd      = Signal()  # level: any DFI phase issuing a command

        regs = csr.Builder(addr_width=4, data_width=32)
        self._id       = regs.add("id", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._scratch  = regs.add("scratch", csr.Register(
            {"v": csr.Field(csr.action.RW, 32, init=0x600D0000)}, access="rw"))
        self._status   = regs.add("status", csr.Register({
            "pll_locked": csr.Field(csr.action.R, 1),
            "init_lock":  csr.Field(csr.action.R, 1),
            "init_stop":  csr.Field(csr.action.R, 1),
            "init_reset": csr.Field(csr.action.R, 1),
            "datavalid":  csr.Field(csr.action.R, strobes),
        }, access="r"))
        self._refresh  = regs.add("refresh_count", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._cycles   = regs.add("cycles", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._timeouts = regs.add("bus_timeouts", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._dficmds  = regs.add("dfi_cmds", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._bridge = csr.Bridge(regs.as_memory_map())
        self.bus = self._bridge.bus

    def elaborate(self, platform):
        m = Module()
        m.submodules.bridge = self._bridge

        m.d.comb += self._id.f.v.r_data.eq(SOC_ID)

        pll_locked_s = Signal()
        init_lock_s  = Signal()
        init_stop_s  = Signal()
        init_reset_s = Signal()
        m.submodules += [
            FFSynchronizer(self.pll_locked, pll_locked_s),
            FFSynchronizer(self.init_lock,  init_lock_s),
            FFSynchronizer(self.init_stop,  init_stop_s),
            FFSynchronizer(self.init_reset, init_reset_s),
        ]
        m.d.comb += [
            self._status.f.pll_locked.r_data.eq(pll_locked_s),
            self._status.f.init_lock.r_data.eq(init_lock_s),
            self._status.f.init_stop.r_data.eq(init_stop_s),
            self._status.f.init_reset.r_data.eq(init_reset_s),
            self._status.f.datavalid.r_data.eq(self.datavalid),
        ]

        def counter(reg, pulse):
            count = Signal(32)
            with m.If(pulse):
                m.d.sync += count.eq(count + 1)
            m.d.comb += reg.f.v.r_data.eq(count)

        refresh_d = Signal()
        m.d.sync += refresh_d.eq(self.refresh_req)
        counter(self._refresh, self.refresh_req & ~refresh_d)
        counter(self._cycles, C(1))
        counter(self._timeouts, self.bus_timeout)
        counter(self._dficmds, self.dfi_cmd)
        return m


# DFI read snooper -----------------------------------------------------------------------------

class DFISnoop(Elaboratable):
    """Captures the DFI read-data bus for ``depth`` cycles after rddata_en.

    Debug aid for read-path timing: arm via CSR, issue a read, then read the
    capture buffer (indexed access: write ``idx``, read ``lo``/``hi``/``flags``).
    Captured per cycle: p0.rddata[31:0] (burst beats 0-1), p1.rddata[31:0]
    (beats 4-5), and flags = {rddata_valid, datavalid strobes}.
    """
    def __init__(self, dfi, datavalid, depth=24):
        self.dfi       = dfi
        self.datavalid = datavalid
        self.depth     = depth

        regs = csr.Builder(addr_width=4, data_width=32)
        self._arm   = regs.add("arm", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._state = regs.add("state", csr.Register(
            {"v": csr.Field(csr.action.R, 2)}, access="r"))
        self._idx   = regs.add("idx", csr.Register(
            {"v": csr.Field(csr.action.RW, 8)}, access="rw"))
        self._lo    = regs.add("lo", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._hi    = regs.add("hi", csr.Register(
            {"v": csr.Field(csr.action.R, 32)}, access="r"))
        self._flags = regs.add("flags", csr.Register(
            {"v": csr.Field(csr.action.R, 8)}, access="r"))
        self._bridge = csr.Bridge(regs.as_memory_map())
        self.bus = self._bridge.bus

    def elaborate(self, platform):
        m = Module()
        m.submodules.bridge = self._bridge

        phases = self.dfi.phases
        trigger = Signal()
        m.d.comb += trigger.eq(phases[0].rddata_en | phases[1].rddata_en)

        buf_lo    = Array([Signal(32, name=f"cap_lo{i}") for i in range(self.depth)])
        buf_hi    = Array([Signal(32, name=f"cap_hi{i}") for i in range(self.depth)])
        buf_flags = Array([Signal(8, name=f"cap_fl{i}") for i in range(self.depth)])

        count = Signal(range(self.depth + 1))
        with m.FSM():
            with m.State("IDLE"):
                m.d.comb += self._state.f.v.r_data.eq(0)
                with m.If(self._arm.f.v.w_stb):
                    m.next = "WAIT"
            with m.State("WAIT"):
                m.d.comb += self._state.f.v.r_data.eq(1)
                m.d.sync += count.eq(0)
                with m.If(trigger):
                    m.next = "CAPTURE"
            with m.State("CAPTURE"):
                m.d.comb += self._state.f.v.r_data.eq(2)
                with m.If(count < self.depth):
                    m.d.sync += [
                        buf_lo[count].eq(phases[0].rddata[:32]),
                        buf_hi[count].eq(phases[1].rddata[:32]),
                        buf_flags[count].eq(Cat(phases[0].rddata_valid,
                                                self.datavalid)),
                        count.eq(count + 1),
                    ]
                with m.Else():
                    m.next = "DONE"
            with m.State("DONE"):
                m.d.comb += self._state.f.v.r_data.eq(3)
                with m.If(self._arm.f.v.w_stb):
                    m.next = "WAIT"

        idx = self._idx.f.v.data
        m.d.comb += [
            self._lo.f.v.r_data.eq(buf_lo[idx]),
            self._hi.f.v.r_data.eq(buf_hi[idx]),
            self._flags.f.v.r_data.eq(buf_flags[idx]),
        ]
        return m


# Bus fabric -----------------------------------------------------------------------------------

class _DRAMWindow(wiring.Component):
    """Memory-map placeholder for the DRAM window resource."""
    def __init__(self):
        super().__init__({})


class BringupSoC(Elaboratable):
    """UART bridge + Wishbone decoder + CSR windows + DRAM window.

    Reusable with either the GW5DDRPHY (hardware) or a simulation PHY: the PHY
    CSR window and status inputs are only created when the PHY provides them.

    Parameters
    ----------
    core : DRAMCore
        Core with ``with_dfii=True`` (``core.bus`` = DFII CSR bus).
    port : NativePort
        Crossbar port for the DRAM window.
    phy : PHY
        PHY; ``bus``/``datavalid``/``init`` are optional.
    divisor : int
        UART divisor.
    timeout : int or None
        Bridge watchdog (cycles).
    """
    def __init__(self, core, port, phy, divisor, timeout=2**22):
        self.core = core
        self.port = port
        self.phy  = phy

        strobes = len(phy.datavalid) if hasattr(phy, "datavalid") else 2
        self.debug = DebugRegs(strobes=strobes)

        self.bridge = UARTWishboneBridge(addr_width=30, divisor=divisor,
                                         timeout=timeout)
        self.rx_i = self.bridge.rx_i
        self.tx_o = self.bridge.tx_o

        self._decoder = wishbone.Decoder(addr_width=30, data_width=32,
                                         granularity=8)
        self._windows = {}

        def add_csr_window(name, bus, base):
            window = WishboneCSRWindow(bus, path=(name,))
            self._decoder.add(window.wb, addr=base)
            self._windows[name] = (window, base)

        add_csr_window("debug", self.debug.bus, DEBUG_BASE)
        add_csr_window("dfii", core.bus, DFII_BASE)
        if hasattr(phy, "bus"):
            add_csr_window("phy", phy.bus, PHY_BASE)
        if core.controller.bandwidth is not None:
            add_csr_window("bandwidth", core.controller.bandwidth.bus,
                           BANDWIDTH_BASE)
        self.snoop = DFISnoop(phy.dfi,
                              phy.datavalid if hasattr(phy, "datavalid") else C(0, 2))
        add_csr_window("snoop", self.snoop.bus, SNOOP_BASE)

        # DRAM window.
        ratio = port.data_width // 32
        dram_addr_width = port.address_width + ratio.bit_length() - 1
        self.wb_dram = wishbone.Interface(
            addr_width  = dram_addr_width,
            data_width  = 32,
            granularity = 8,
            path        = ("dram",))
        dram_mm = MemoryMap(addr_width=dram_addr_width + 2, data_width=8)
        dram_mm.add_resource(_DRAMWindow(), name=("dram",),
                             size=2**(dram_addr_width + 2))
        self.wb_dram.memory_map = dram_mm
        # Flipped: the decoder drives the bus, Wishbone2Native serves it.
        self._decoder.add(wiring.flipped(self.wb_dram), addr=DRAM_BASE)
        self._wb2native = Wishbone2Native(self.wb_dram, port)

        self.memory_map = self._decoder.bus.memory_map

    def dump_csr_map(self):
        """Register map as {name: {"addr": byte_addr, "size": bytes}}."""
        resources = {}
        for prefix, (window, base) in self._windows.items():
            for info in window.wb.memory_map.all_resources():
                name = [prefix]
                for elem in info.path:
                    if isinstance(elem, tuple):
                        name += [str(x) for x in elem]
                    else:
                        name.append(str(elem))
                resources["__".join(name)] = {"addr": base + info.start,
                                              "size": info.end - info.start}
        resources["dram"] = {"addr": DRAM_BASE,
                             "size": 2**self.wb_dram.memory_map.addr_width}
        return resources

    def elaborate(self, platform):
        m = Module()
        m.submodules.bridge    = self.bridge
        m.submodules.debug     = self.debug
        m.submodules.snoop     = self.snoop
        m.submodules.decoder   = self._decoder
        m.submodules.wb2native = self._wb2native
        for name, (window, _base) in self._windows.items():
            m.submodules[f"win_{name}"] = window

        connect(m, self.bridge.wb, self._decoder.bus)

        m.d.comb += self.debug.bus_timeout.eq(self.bridge.bus_timeout)
        refresher = self.core.controller.refresher
        m.d.comb += self.debug.refresh_req.eq(refresher.cmd.valid & refresher.cmd.ready)
        if hasattr(self.phy, "datavalid"):
            m.d.comb += self.debug.datavalid.eq(self.phy.datavalid)
        phases = self.phy.dfi.phases
        m.d.comb += self.debug.dfi_cmd.eq(
            (phases[0].cs_n != 2**len(phases[0].cs_n) - 1)
            | (phases[1].cs_n != 2**len(phases[1].cs_n) - 1))
        if hasattr(getattr(self.phy, "init", None), "lock"):
            m.d.comb += [
                self.debug.init_lock.eq(self.phy.init.lock),
                self.debug.init_stop.eq(self.phy.init.stop),
                self.debug.init_reset.eq(self.phy.init.reset),
            ]
        return m


# CRG ------------------------------------------------------------------------------------------

class _CRG(Elaboratable):
    """clk50 -> PLL (200 MHz) -> DHCE -> sys2x; CLKDIV/2 -> sync (100 MHz).

    ``stop``/``reset`` come from ``GW5DDRPHYInit`` (ECLK stop / divider reset
    during the DDRDLL update sequence). The ``init`` domain runs on raw clk50.
    Port of the litex-boards Tang Mega 138K Pro DDR3 CRG.
    """
    def __init__(self, sys_clk_freq=100e6):
        assert sys_clk_freq == 100e6, "PLL parameters are fixed for 100 MHz"
        self.sys_clk_freq = sys_clk_freq
        self.stop       = Signal()  # from phy.init.stop
        self.reset      = Signal()  # from phy.init.reset
        self.pll_locked = Signal()

    def elaborate(self, platform):
        m = Module()

        # "sync"/"sys2x"/"init" are created by the top level; only the local
        # power-on-reset domain is owned here.
        m.domains += ClockDomain("por", reset_less=True, local=True)

        # Note: the dock's rst button (pin U4) is NOT used: it sits on the
        # 1.5 V DDR3 bank and observed noise glitches (sampled pll_locked=0,
        # random sync-domain resets killing UART transactions during DDR
        # activity). Power-on reset only; reload the bitstream to reset.
        clk50_port = platform.request("clk50", 0, dir="-")
        clk50 = Signal()
        m.submodules.clk50_buf = IOBufferInstance(clk50_port.io, i=clk50)

        # Power-on reset (raw clk50).
        m.d.comb += ClockSignal("por").eq(clk50)
        por_count = Signal(16, init=2**16 - 1)
        por_done  = Signal()
        m.d.comb += por_done.eq(por_count == 0)
        with m.If(~por_done):
            m.d.por += por_count.eq(por_count - 1)

        # PLL: 50 MHz -> 200 MHz (VCO 1200 MHz).
        # PFD = 50/IDIV = 50 MHz; VCO = PFD*FBDIV*MDIV = 50*1*24 = 1200 MHz;
        # CLKOUT0 = VCO/ODIV0 = 1200/6 = 200 MHz. (GW5AST uses the PLL
        # primitive; parameters ported from litex GW5APLL.)
        pll_locked = Signal()
        pll_reset  = Signal()
        sys2x_i    = Signal()
        m.d.comb += pll_reset.eq(~por_done)
        m.submodules.pll = Instance("PLL",
            p_FCLKIN            = "50",
            p_IDIV_SEL          = 1,
            p_FBDIV_SEL         = 1,
            p_MDIV_SEL          = 24,
            p_MDIV_FRAC_SEL     = 0,
            p_ODIV0_SEL         = 6,
            p_ODIV0_FRAC_SEL    = 0,
            p_ODIV1_SEL         = 8,
            p_ODIV2_SEL         = 8,
            p_ODIV3_SEL         = 8,
            p_ODIV4_SEL         = 8,
            p_ODIV5_SEL         = 8,
            p_ODIV6_SEL         = 8,
            p_CLKOUT0_EN        = "TRUE",
            p_CLKOUT1_EN        = "FALSE",
            p_CLKOUT2_EN        = "FALSE",
            p_CLKOUT3_EN        = "FALSE",
            p_CLKOUT4_EN        = "FALSE",
            p_CLKOUT5_EN        = "FALSE",
            p_CLKOUT6_EN        = "FALSE",
            p_CLKOUT0_DT_DIR    = 1,
            p_CLKOUT1_DT_DIR    = 1,
            p_CLKOUT2_DT_DIR    = 1,
            p_CLKOUT3_DT_DIR    = 1,
            p_CLKOUT0_DT_STEP   = 0,
            p_CLKOUT1_DT_STEP   = 0,
            p_CLKOUT2_DT_STEP   = 0,
            p_CLKOUT3_DT_STEP   = 0,
            p_CLK0_IN_SEL       = 0,
            p_CLK0_OUT_SEL      = 0,
            p_CLK1_IN_SEL       = 0,
            p_CLK1_OUT_SEL      = 0,
            p_CLK2_IN_SEL       = 0,
            p_CLK2_OUT_SEL      = 0,
            p_CLK3_IN_SEL       = 0,
            p_CLK3_OUT_SEL      = 0,
            p_CLK4_IN_SEL       = 0,
            p_CLK4_OUT_SEL      = 0,
            p_CLK5_IN_SEL       = 0,
            p_CLK5_OUT_SEL      = 0,
            p_CLKFB_SEL         = "INTERNAL",
            p_DYN_DPA_EN        = "FALSE",
            p_CLKOUT0_PE_COARSE = 0,
            p_CLKOUT0_PE_FINE   = 0,
            p_CLKOUT1_PE_COARSE = 0,
            p_CLKOUT1_PE_FINE   = 0,
            p_CLKOUT2_PE_COARSE = 0,
            p_CLKOUT2_PE_FINE   = 0,
            p_CLKOUT3_PE_COARSE = 0,
            p_CLKOUT3_PE_FINE   = 0,
            p_CLKOUT4_PE_COARSE = 0,
            p_CLKOUT4_PE_FINE   = 0,
            p_CLKOUT5_PE_COARSE = 0,
            p_CLKOUT5_PE_FINE   = 0,
            p_CLKOUT6_PE_COARSE = 0,
            p_CLKOUT6_PE_FINE   = 0,
            p_DYN_PE0_SEL       = "FALSE",
            p_DYN_PE1_SEL       = "FALSE",
            p_DYN_PE2_SEL       = "FALSE",
            p_DYN_PE3_SEL       = "FALSE",
            p_DYN_PE4_SEL       = "FALSE",
            p_DYN_PE5_SEL       = "FALSE",
            p_DYN_PE6_SEL       = "FALSE",
            p_DE0_EN            = "FALSE",
            p_DE1_EN            = "FALSE",
            p_DE2_EN            = "FALSE",
            p_DE3_EN            = "FALSE",
            p_DE4_EN            = "FALSE",
            p_DE5_EN            = "FALSE",
            p_DE6_EN            = "FALSE",
            p_RESET_I_EN        = "FALSE",
            p_RESET_O_EN        = "FALSE",
            p_SSC_EN            = "FALSE",
            p_DYN_IDIV_SEL      = "FALSE",
            p_DYN_FBDIV_SEL     = "FALSE",
            p_DYN_ODIV0_SEL     = "FALSE",
            p_DYN_ODIV1_SEL     = "FALSE",
            p_DYN_ODIV2_SEL     = "FALSE",
            p_DYN_ODIV3_SEL     = "FALSE",
            p_DYN_ODIV4_SEL     = "FALSE",
            p_DYN_ODIV5_SEL     = "FALSE",
            p_DYN_ODIV6_SEL     = "FALSE",
            p_DYN_DT0_SEL       = "FALSE",
            p_DYN_DT1_SEL       = "FALSE",
            p_DYN_DT2_SEL       = "FALSE",
            p_DYN_DT3_SEL       = "FALSE",
            p_DYN_ICP_SEL       = "FALSE",
            p_DYN_LPF_SEL       = "FALSE",
            i_CLKIN             = clk50,
            i_CLKFB             = C(0),
            i_RESET             = pll_reset,
            i_PLLPWD            = C(0),
            i_RESET_I           = C(0),
            i_RESET_O           = C(0),
            i_PSDIR             = C(0),
            i_PSSEL             = C(0, 3),
            i_PSPULSE           = C(0),
            i_SSCPOL            = C(0),
            i_SSCON             = C(0),
            i_SSCMDSEL          = C(0, 7),
            i_SSCMDSEL_FRAC     = C(0, 3),
            i_FBDSEL            = C(0, 6),
            i_IDSEL             = C(0, 6),
            i_MDSEL             = C(0, 7),
            i_MDSEL_FRAC        = C(0, 3),
            i_ODSEL0            = C(0, 7),
            i_ODSEL0_FRAC       = C(0, 3),
            i_ODSEL1            = C(0, 7),
            i_ODSEL2            = C(0, 7),
            i_ODSEL3            = C(0, 7),
            i_ODSEL4            = C(0, 7),
            i_ODSEL5            = C(0, 7),
            i_ODSEL6            = C(0, 7),
            i_DT0               = C(0, 4),
            i_DT1               = C(0, 4),
            i_DT2               = C(0, 4),
            i_DT3               = C(0, 4),
            i_ENCLK0            = C(1),
            i_ENCLK1            = C(1),
            i_ENCLK2            = C(1),
            i_ENCLK3            = C(1),
            i_ENCLK4            = C(1),
            i_ENCLK5            = C(1),
            i_ENCLK6            = C(1),
            i_ICPSEL            = C(0, 6),
            i_LPFRES            = C(0, 3),
            i_LPFCAP            = C(0, 2),
            o_LOCK              = pll_locked,
            o_CLKOUT0           = sys2x_i,
        )
        m.d.comb += self.pll_locked.eq(pll_locked)

        # sys2x: 200 MHz, gated during the DDRDLL update sequence.
        sys2x = Signal()
        m.submodules.dhce = Instance("DHCE",
            i_CLKIN  = sys2x_i,
            i_CEN    = self.stop,
            o_CLKOUT = sys2x,
        )
        m.d.comb += ClockSignal("sys2x").eq(sys2x)

        # sync: 100 MHz (sys2x / 2), divider reset by the init sequencer.
        sys_clk = Signal()
        m.submodules.clkdiv = Instance("CLKDIV",
            p_DIV_MODE = "2",
            i_CALIB    = C(0),
            i_HCLKIN   = sys2x,
            i_RESETN   = ~self.reset,
            o_CLKOUT   = sys_clk,
        )
        m.d.comb += ClockSignal("sync").eq(sys_clk)
        m.submodules.rst_sync = ResetSynchronizer(
            ~pll_locked | self.reset, domain="sync")

        # init: raw clk50.
        m.d.comb += [
            ClockSignal("init").eq(clk50),
            ResetSignal("init").eq(pll_reset),
        ]

        # Clock constraints are passed as explicit SDC via platform.build
        # (add_constraints): Amaranth's hierarchical net names do not survive
        # Gowin synthesis flattening (see main()).
        return m


# DDR3 pads adapter ------------------------------------------------------------------------------

def ddr3_x16_resource():
    """x16-only DDR3 resource for the Tang Mega 138K Pro SOM.

    The platform's full "ddr3" resource describes the 32-bit-capable pinout,
    but the SOM routes a single x16 chip (H5TQ4G63EFR) on the lower half.
    Constraining the unused dq[16:]/dqs[2:]/dm[2:] pins makes Gowin PnR fail
    on the orphaned differential pads, so this variant lists only the wired
    pins (subset of the platform file's DDR3Resource).
    """
    from amaranth.build import Attrs
    from amaranth_boards.resources import DDR3Resource
    return DDR3Resource("ddr3x16", 0,
        rst_n="N8", clk_p="M2", clk_n="L2", clk_en="L3",
        cs_n="L4", we_n="J3", ras_n="H2", cas_n="H1",
        a="N1 R1 R2 N2 P1 T2 N4 U1 T4 T3 M1 P4 N3 U2 U5",
        ba="M4 L5 K3",
        dqs_p="J4 H7",
        dqs_n="H4 G7",
        dq="G4 J6 L8 G5 K7 J5 K8 K6 "
           "E6 H8 H6 G8 D6 F8 G6 F7",
        dm="F4 H9",
        odt="J1",
        attrs=Attrs(IO_TYPE="SSTL15", PULL_MODE="NONE", DRIVE="12",
                    BANK_VCCIO="1.5"),
        diff_attrs=Attrs(IO_TYPE="SSTL15D", PULL_MODE="NONE", DRIVE="8",
                         BANK_VCCIO="1.5"))


class _BoardDDR3Pads:
    """GW5DDRPHY pads view of the platform DDR3 resource (dir="-").

    dq/dqs are handed to the PHY as raw IO (the PHY instantiates the IOBUFs);
    command/address are plain signals buffered by the SoC top.
    """
    def __init__(self, res, databits=16):
        strobes = databits//8
        self.clk_p   = [res.clk.p]
        self.clk_n   = [res.clk.n]
        self.dq      = res.dq.io[:databits]
        self.dqs_p   = [res.dqs.p[i] for i in range(strobes)]
        self.dqs_n   = [res.dqs.n[i] for i in range(strobes)]
        # Outputs driven by the PHY, buffered onto pins by the top level.
        self.a       = Signal(len(res.a.io),  name="ddram_a")
        self.ba      = Signal(len(res.ba.io), name="ddram_ba")
        self.ras_n   = Signal(name="ddram_ras_n")
        self.cas_n   = Signal(name="ddram_cas_n")
        self.we_n    = Signal(name="ddram_we_n")
        self.cs_n    = Signal(name="ddram_cs_n")
        self.cke     = Signal(name="ddram_cke")
        self.odt     = Signal(name="ddram_odt")
        self.reset_n = Signal(name="ddram_reset_n")
        self.dm      = Signal(strobes, name="ddram_dm")


# Top ------------------------------------------------------------------------------------------

class Top(Elaboratable):
    def __init__(self, platform, sys_clk_freq=100e6, baudrate=115200,
                 read_latency_extra=2):
        self.platform     = platform
        self.sys_clk_freq = sys_clk_freq
        self.baudrate     = baudrate

        platform.add_resources([ddr3_x16_resource()])
        self.ddram = platform.request("ddr3x16", 0, dir="-")
        self.uart  = platform.request("uart", 0)
        self.leds  = [platform.request("led", i) for i in range(4)]

        self.crg    = _CRG(sys_clk_freq)
        self.module = H5TQ4G63EFR(sys_clk_freq, "1:2")
        self.pads   = _BoardDDR3Pads(self.ddram, databits=16)
        self.phy    = GW5DDRPHY(self.pads, sys_clk_freq=sys_clk_freq,
                                read_latency_extra=read_latency_extra,
                                early_write_oe=True)
        self.core   = DRAMCore(self.phy, self.module, sys_clk_freq,
                               with_dfii=True, dfii_sel_init=0,
                               controller_settings=ControllerSettings(
                                   with_bandwidth=True))
        self.port   = self.core.crossbar.get_port()
        self.soc    = BringupSoC(self.core, self.port, self.phy,
                                 divisor=round(sys_clk_freq/baudrate))

    def elaborate(self, platform):
        m = Module()

        m.domains += ClockDomain("sync")
        m.domains += ClockDomain("sys2x", reset_less=True)
        m.domains += ClockDomain("init")

        m.submodules.crg  = self.crg
        m.submodules.phy  = self.phy
        m.submodules.core = self.core
        m.submodules.soc  = self.soc

        # PHY init sequencer <-> CRG (ECLK stop / divider reset).
        m.d.comb += [
            self.crg.stop.eq(self.phy.init.stop),
            self.crg.reset.eq(self.phy.init.reset),
            self.soc.debug.pll_locked.eq(self.crg.pll_locked),
        ]

        # DDR3 command/address pin buffers (dq/dqs/clk are driven inside the PHY).
        pads, res = self.pads, self.ddram
        m.submodules.a_buf     = IOBufferInstance(res.a.io,       o=pads.a)
        m.submodules.ba_buf    = IOBufferInstance(res.ba.io,      o=pads.ba)
        m.submodules.ras_buf   = IOBufferInstance(res.ras.io,     o=pads.ras_n)
        m.submodules.cas_buf   = IOBufferInstance(res.cas.io,     o=pads.cas_n)
        m.submodules.we_buf    = IOBufferInstance(res.we.io,      o=pads.we_n)
        m.submodules.cs_buf    = IOBufferInstance(res.cs.io,      o=pads.cs_n)
        m.submodules.cke_buf   = IOBufferInstance(res.clk_en.io,  o=pads.cke)
        m.submodules.odt_buf   = IOBufferInstance(res.odt.io,     o=pads.odt)
        m.submodules.rst_buf   = IOBufferInstance(res.rst.io,     o=pads.reset_n)
        m.submodules.dm_buf    = IOBufferInstance(res.dm.io,      o=pads.dm)

        # UART.
        m.d.comb += [
            self.soc.rx_i.eq(self.uart.rx.i),
            self.uart.tx.o.eq(self.soc.tx_o),
        ]

        # LEDs: sys heartbeat, init heartbeat, PLL lock, DLL lock.
        sys_beat = Signal(27)
        m.d.sync += sys_beat.eq(sys_beat + 1)
        init_beat = Signal(26)
        m.d.init += init_beat.eq(init_beat + 1)
        m.d.comb += [
            self.leds[0].o.eq(sys_beat[-1]),
            self.leds[1].o.eq(init_beat[-1]),
            self.leds[2].o.eq(self.crg.pll_locked),
            self.leds[3].o.eq(self.phy.init.lock),
        ]
        return m


# Build ----------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--read-latency-extra", type=int, default=1,
                        help="extra sys cycles on the PHY rddata_valid window "
                             "(1 measured on this board: read data aligned at "
                             "bitslip 2, see GW5DDRPHY)")
    parser.add_argument("--build-dir", default="build/tang_mega_138k_pro_soc")
    parser.add_argument("--no-build", action="store_true",
                        help="Elaborate and write build files without running gw_sh")
    args = parser.parse_args()

    from amaranth_boards.tang_mega_138k_pro_dock import TangMega138kProDockPlatform

    platform = TangMega138kProDockPlatform(toolchain="Gowin")
    top = Top(platform, baudrate=args.baudrate,
              read_latency_extra=args.read_latency_extra)

    os.makedirs(args.build_dir, exist_ok=True)
    csr_map = top.soc.dump_csr_map()
    with open(os.path.join(args.build_dir, "csr.json"), "w") as f:
        json.dump(csr_map, f, indent=2)
    print("Address map (byte addresses over the UART bridge):")
    for name, info in csr_map.items():
        print(f"  {info['addr']:#010x} {name} ({info['size']} bytes)")

    result = platform.build(
        top,
        name       = "soc",
        build_dir  = args.build_dir,
        do_build   = not args.no_build,
        do_program = False,
        # Internal clock nets, post-flattening names: the domain clock signals
        # ("clk" = sync @100 MHz, "sys2x_clk" @200 MHz) and the PLL output
        # ("sys2x_i" @200 MHz). Verify in impl/pnr/project_tr_content.html.
        add_constraints = (
            "create_clock -name sys2x_i -period 5.0 [get_nets {crg/sys2x_i}]\n"
            "create_clock -name sys2x -period 5.0 [get_nets {sys2x_clk}]\n"
            "create_clock -name sys -period 10.0 [get_nets {clk}]\n"
        ),
    )
    if args.no_build:
        result.execute_local(args.build_dir, run_script=False)
    print(f"Build artifacts in {args.build_dir}")


if __name__ == "__main__":
    main()
