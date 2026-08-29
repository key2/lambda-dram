#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2019 David Shah <dave@ds0.me>
# Copyright (c) 2019-2020 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2022 Icenowy Zheng <icenowy@aosc.io>
# Copyright (c) 2023 Gwenhael Goavec-Merou <gwenhael@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""1:2 frequency-ratio DDR3 PHY for Gowin GW5A (e.g. Sipeed Tang Mega 138K Pro Dock).

DDR3: 800 MT/s (sys 100MHz / sys2x 200MHz / DRAM clock 400MHz via OSER4).

Clock domains: ``sync`` (sys), ``sys2x``, ``init`` (initialization sequencing).

Uses Gowin GW5A primitives (DDRDLL, DQS, OSER4, OSER4_MEM, IDES4_MEM, IODELAY,
ELVDS_OBUF/IOBUF, IOBUF): synthesis with the Gowin toolchain or Apicula is
required; the PHY cannot be simulated without vendor models.
"""

from functools import reduce
from operator import or_

from amaranth.hdl import *
from amaranth.lib import wiring
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.wiring import In, Out, connect, flipped

from amaranth_soc import csr

from lambda_dram.common import (PhySettings, get_default_cl, get_default_cwl, get_sys_latency,
                                get_sys_phase)
from lambda_dram import dfi

# BitSlip ------------------------------------------------------------------------------------------

class BitSlip(Elaboratable):
    def __init__(self, dw, rst=None, slp=None, cycles=1):
        self.dw     = dw
        self.cycles = cycles
        self.i   = Signal(dw)
        self.o   = Signal(dw)
        self.rst = Signal() if rst is None else rst
        self.slp = Signal() if slp is None else slp

    def elaborate(self, platform):
        m = Module()
        dw, cycles = self.dw, self.cycles
        value = Signal(range(cycles*dw))
        with m.If(self.slp):
            m.d.sync += value.eq(value + 1)
        with m.If(self.rst):
            m.d.sync += value.eq(0)

        r = Signal((cycles+1)*dw, reset_less=True)
        m.d.sync += r.eq(Cat(r[dw:], self.i))
        with m.Switch(value):
            for i in range(cycles*dw):
                with m.Case(i):
                    m.d.comb += self.o.eq(r[i:dw+i])
        return m

# TappedDelayLine ----------------------------------------------------------------------------------

class TappedDelayLine(Elaboratable):
    def __init__(self, signal, ntaps):
        self.input = signal
        self.taps  = [Signal.like(signal, name=f"tap{i}") for i in range(ntaps)]
        self.output = self.taps[-1]

    def elaborate(self, platform):
        m = Module()
        for i, tap in enumerate(self.taps):
            m.d.sync += tap.eq(self.input if i == 0 else self.taps[i-1])
        return m

# Gowin GW5A DDR PHY Initialization ----------------------------------------------------------------

class GW5DDRPHYInit(Elaboratable):
    """DDRDLL/ECLK initialization sequencer (runs in the ``init`` clock domain)."""
    def __init__(self):
        self.pause = Signal()
        self.stop  = Signal()
        self.delay = Signal(8)
        self.reset = Signal()
        self.lock  = Signal()  # DDRDLL lock (synchronized, "init" domain)

    def elaborate(self, platform):
        m = Module()

        new_lock = Signal()
        update   = Signal()
        stop     = Signal()
        freeze   = Signal()
        pause    = Signal()
        reset    = Signal()

        # DDRDLL instance --------------------------------------------------------------------------
        _lock = Signal()
        delay = Signal(8)
        m.submodules.ddrdll = Instance("DDRDLL",
            p_SCAL_EN  = "false",
            i_RESET    = ResetSignal("init"),
            i_CLKIN    = ClockSignal("sys2x"),
            i_UPDNCNTL = ~update,
            i_STOP     = freeze,
            o_STEP     = delay,
            o_LOCK     = _lock,
        )
        lock   = Signal()
        lock_d = Signal()
        m.submodules.lock_sync = FFSynchronizer(_lock, lock, o_domain="init")
        m.d.init += lock_d.eq(lock)
        m.d.comb += new_lock.eq(lock & ~lock_d)

        # DDRDLL/ECLK initialization sequence (timeline in "init" domain) --------------------------
        t = 8  # in cycles
        events = [
            ( 1*t, [freeze.eq(1)]),  # Freeze DDRDLL
            ( 2*t, [  stop.eq(1)]),  # Stop ECLK domain
            ( 3*t, [ reset.eq(1)]),  # Reset ECLK domain
            ( 4*t, [ reset.eq(0)]),  # Release ECLK domain reset
            ( 5*t, [  stop.eq(0)]),  # Release ECLK domain stop
            ( 6*t, [freeze.eq(0)]),  # Release DDRDLL freeze
            ( 7*t, [ pause.eq(1)]),  # Pause DQSBUFM
            ( 8*t, [update.eq(1)]),  # Update DDRDLL
            ( 9*t, [update.eq(0)]),  # Release DDRDLL update
            (10*t, [ pause.eq(0)]),  # Release DQSBUFM pause
        ]
        lastevent = max(e[0] for e in events)
        counter = Signal(range(lastevent + 1))
        with m.If(counter != 0):
            m.d.init += counter.eq(counter + 1)
            with m.If(counter == lastevent):
                m.d.init += counter.eq(0)
        with m.Elif(new_lock):
            m.d.init += counter.eq(1)
        for ev_time, stmts in events:
            with m.If(counter == ev_time):
                m.d.init += stmts

        m.d.comb += [
            self.pause.eq(pause),
            self.stop.eq(stop),
            self.delay.eq(delay),
            self.reset.eq(reset),
            self.lock.eq(lock),
        ]
        return m

# Pads ----------------------------------------------------------------------------------------------

class GW5DDRPHYPads:
    """DDR3 pads for the GW5A PHY.

    ``dq``, ``dqs_p``, ``dqs_n`` must be IOPort (inout) objects; the rest are
    plain output Signals/IOPorts.
    """
    def __init__(self, databits=16, addressbits=14, bankbits=3, nclks=1):
        strobes = databits//8
        self.clk_p   = [IOPort(1, name=f"ddram_clk_p{i}") for i in range(nclks)]
        self.clk_n   = [IOPort(1, name=f"ddram_clk_n{i}") for i in range(nclks)]
        self.a       = Signal(addressbits, name="ddram_a")
        self.ba      = Signal(bankbits, name="ddram_ba")
        self.ras_n   = Signal(name="ddram_ras_n")
        self.cas_n   = Signal(name="ddram_cas_n")
        self.we_n    = Signal(name="ddram_we_n")
        self.cs_n    = Signal(name="ddram_cs_n")
        self.cke     = Signal(name="ddram_cke")
        self.odt     = Signal(name="ddram_odt")
        self.reset_n = Signal(name="ddram_reset_n")
        self.dm      = Signal(strobes, name="ddram_dm")
        self.dq      = IOPort(databits, name="ddram_dq")
        self.dqs_p   = [IOPort(1, name=f"ddram_dqs_p{i}") for i in range(strobes)]
        self.dqs_n   = [IOPort(1, name=f"ddram_dqs_n{i}") for i in range(strobes)]

# Gowin GW5A DDR PHY -------------------------------------------------------------------------------

class GW5DDRPHY(Elaboratable):
    """GW5A DDR3 PHY (1:2). CSR bus exposed as ``self.bus`` (read leveling control)."""
    def __init__(self, pads,
                 sys_clk_freq = 100e6,
                 cl           = None,
                 cwl          = None,
                 cmd_delay    = 0,
                 clk_polarity = 0,
                 dm_remapping = None,
                 csr_addr_width = 8,
                 csr_data_width = 32,
                 read_latency_extra = 0,
                 early_write_oe = False):
        assert isinstance(cmd_delay, int) and cmd_delay < 128
        self.pads         = pads
        self.sys_clk_freq = sys_clk_freq
        self.cmd_delay    = cmd_delay
        self.clk_polarity = clk_polarity
        self.dm_remapping = dm_remapping or {}
        # early_write_oe: open the DQ/DQS output-enable windows one sys cycle
        # earlier than litedram's timing. Hardware bring-up on the Tang Mega
        # 138K Pro Dock (GW5AST-138) showed the OSER4_MEM TX (tristate) path
        # taking effect ~2 beats later than the data path: the first two
        # beats of every write burst were never driven, so the DRAM stored
        # garbage in cells 0-1 of each burst (cells 2-7 exact). Opening OE a
        # cycle early is equivalent to the continuous DQS of back-to-back
        # writes and fixes the first-beats corruption.
        self.early_write_oe = early_write_oe

        memtype     = "DDR3"
        tck         = 2/(2*2*sys_clk_freq)
        addressbits = len(pads.a)
        bankbits    = len(pads.ba)
        nranks      = 1
        databits    = len(pads.dq)
        nphases     = 2
        assert databits % 8 == 0
        self.databits = databits

        # Init -------------------------------------------------------------------------------------
        self.init = GW5DDRPHYInit()

        # Parameters -------------------------------------------------------------------------------
        cl  = get_default_cl(memtype, tck) if cl is None else cl
        cwl = get_default_cwl(memtype, tck) if cwl is None else cwl
        cl_sys_latency  = get_sys_latency(nphases, cl)
        cwl_sys_latency = get_sys_latency(nphases, cwl)
        self.cl_sys_latency  = cl_sys_latency
        self.cwl_sys_latency = cwl_sys_latency

        # CSRs -------------------------------------------------------------------------------------
        strobes = databits//8
        regs = csr.Builder(addr_width=csr_addr_width, data_width=csr_data_width)
        self._dly_sel = regs.add("dly_sel", csr.Register(
            {"sel": csr.Field(csr.action.RW, strobes)}, access="rw"))
        self._rdly_dq_rst = regs.add("rdly_dq_rst", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._rdly_dq_inc = regs.add("rdly_dq_inc", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._rdly_dq_bitslip_rst = regs.add("rdly_dq_bitslip_rst", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._rdly_dq_bitslip = regs.add("rdly_dq_bitslip", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._burstdet_clr = regs.add("burstdet_clr", csr.Register(
            {"v": csr.Field(csr.action.W, 1)}, access="w"))
        self._burstdet_seen = regs.add("burstdet_seen", csr.Register(
            {"v": csr.Field(csr.action.R, strobes)}, access="r"))
        self._bridge = csr.Bridge(regs.as_memory_map())
        self.bus = self._bridge.bus  # CSR bus (with memory_map)

        # Observation
        self.datavalid = Signal(strobes)

        # PHY settings -----------------------------------------------------------------------------
        rdphase = get_sys_phase(nphases, cl_sys_latency, cl)
        wrphase = get_sys_phase(nphases, cwl_sys_latency, cwl)
        self.settings = PhySettings(
            phytype       = "GW5DDRPHY",
            memtype       = memtype,
            databits      = databits,
            dfi_databits  = 4*databits,
            nranks        = nranks,
            nphases       = nphases,
            rdphase       = rdphase,
            wrphase       = wrphase,
            cl            = cl,
            cwl           = cwl,
            # + read_latency_extra: shifts the rddata_valid window (in sys
            # cycles) to center the returned data inside the 4-position
            # bitslip range. Hardware bring-up on the Tang Mega 138K Pro Dock
            # measured the data ~2 cycles later than litedram's cl_sys + 9
            # (bitslip would have needed position ~6 of 4): use extra=2 there.
            read_latency  = cl_sys_latency + 9 + read_latency_extra,
            write_latency = cwl_sys_latency - 1,
            read_leveling = True,
            bitslips      = 4,
            delays        = 8,
        )

        # DFI Interface ----------------------------------------------------------------------------
        self.dfi = dfi.Interface(addressbits, bankbits, nranks, 4*databits, nphases)

    def elaborate(self, platform):
        m = Module()
        pads     = self.pads
        dfi_if   = self.dfi
        databits = self.databits
        nphases  = 2
        strobes  = databits//8

        m.submodules.init = self.init
        m.submodules.bridge = self._bridge

        dly_sel          = self._dly_sel.f.sel.data
        rdly_rst_stb     = self._rdly_dq_rst.f.v.w_stb
        rdly_inc_stb     = self._rdly_dq_inc.f.v.w_stb
        bitslip_rst_stb  = self._rdly_dq_bitslip_rst.f.v.w_stb
        bitslip_stb      = self._rdly_dq_bitslip.f.v.w_stb
        burstdet_clr_stb = self._burstdet_clr.f.v.w_stb
        burstdet_seen    = Signal(strobes)
        m.d.comb += self._burstdet_seen.f.v.r_data.eq(burstdet_seen)

        bl8_chunk = Signal()

        # Clock ------------------------------------------------------------------------------------
        clk_pattern = {0: 0b1010, 1: 0b0101}[self.clk_polarity]
        for i in range(len(pads.clk_p)):
            pad_oddrx2f = Signal(name=f"clk{i}_oddrx2f")
            pad_clk     = Signal(name=f"clk{i}_dly")
            m.submodules[f"clk{i}_oser"] = Instance("OSER4",
                p_TXCLK_POL = 0b0,
                i_RESET = ResetSignal("sync"),
                i_PCLK  = ClockSignal("sync"),
                i_FCLK  = ClockSignal("sys2x"),
                **{f"i_TX{n}": C(0b0) for n in range(2)},
                **{f"i_D{n}": C((clk_pattern >> n) & 0b1) for n in range(4)},
                o_Q0    = pad_oddrx2f,
            )
            m.submodules[f"clk{i}_dlyi"] = Instance("IODELAY",
                p_C_STATIC_DLY = self.cmd_delay,
                p_DYN_DLY_EN   = "FALSE",
                p_ADAPT_EN     = "FALSE",
                i_SDTAP   = C(0),
                i_DLYSTEP = C(0, 8),
                i_VALUE   = C(0),
                i_DI      = pad_oddrx2f,
                o_DO      = pad_clk,
            )
            m.submodules[f"clk{i}_obuf"] = Instance("ELVDS_OBUF",
                i_I  = pad_clk,
                o_O  = pads.clk_p[i],
                o_OB = pads.clk_n[i],
            )

        # Commands ---------------------------------------------------------------------------------
        commands = {
            # Pad name: (DFI name, Pad type (required or optional))
            "reset_n": ("reset_n", "optional"),
            "cs_n":    ("cs_n",    "optional"),
            "a":       ("address", "required"),
            "ba":      ("bank",    "required"),
            "ras_n":   ("ras_n",   "required"),
            "cas_n":   ("cas_n",   "required"),
            "we_n":    ("we_n",    "required"),
            "cke":     ("cke",     "optional"),
            "odt":     ("odt",     "optional"),
        }
        for pad_name, (dfi_name, pad_type) in commands.items():
            pad = getattr(pads, pad_name, None)
            if pad is None:
                if pad_type == "required":
                    raise ValueError(f"DRAM pad {pad_name} required but not found in pads.")
                continue
            for i in range(len(pad)):
                pad_oddrx2f = Signal(name=f"{pad_name}{i}_oddrx2f")
                m.submodules[f"{pad_name}{i}_oser"] = Instance("OSER4",
                    p_TXCLK_POL = 0b0,
                    i_RESET = ResetSignal("sync"),
                    i_PCLK  = ClockSignal("sync"),
                    i_FCLK  = ClockSignal("sys2x"),
                    **{f"i_TX{n}": C(0b0) for n in range(2)},
                    **{f"i_D{n}": getattr(dfi_if.phases[n//2], dfi_name)[i] for n in range(4)},
                    o_Q0    = pad_oddrx2f,
                )
                m.submodules[f"{pad_name}{i}_dly"] = Instance("IODELAY",
                    p_C_STATIC_DLY = self.cmd_delay,
                    p_DYN_DLY_EN   = "FALSE",
                    p_ADAPT_EN     = "FALSE",
                    i_SDTAP   = C(0),
                    i_DLYSTEP = C(0, 8),
                    i_VALUE   = C(0),
                    i_DI      = pad_oddrx2f,
                    o_DO      = pad[i],
                )

        # DQS/DM/DQ --------------------------------------------------------------------------------
        dq_oe         = Signal()
        dqs_re        = Signal()
        dqs_oe        = Signal()
        dqs_postamble = Signal()
        dqs_preamble  = Signal()
        for i in range(strobes):
            # DQS
            dqs_i    = Signal(name=f"dqs{i}_i")
            dqsr90   = Signal(name=f"dqs{i}_r90")
            dqsw270  = Signal(name=f"dqs{i}_w270")
            dqsw     = Signal(name=f"dqs{i}_w")
            rdpntr   = Signal(3, name=f"dqs{i}_rdpntr")
            wrpntr   = Signal(3, name=f"dqs{i}_wrpntr")
            rdly     = Signal(3, name=f"dqs{i}_rdly")
            burstdet = Signal(name=f"dqs{i}_burstdet")
            with m.If(dly_sel[i] & rdly_rst_stb):
                m.d.sync += rdly.eq(0)
            with m.If(dly_sel[i] & rdly_inc_stb):
                m.d.sync += rdly.eq(rdly + 1)
            m.submodules[f"dqs{i}"] = Instance("DQS",
                p_DQS_MODE = "X2_DDR3",
                # Clocks / Reset
                i_RESET    = ResetSignal("sync"),
                i_PCLK     = ClockSignal("sync"),
                i_FCLK     = ClockSignal("sys2x"),
                i_DLLSTEP  = self.init.delay,
                i_HOLD     = self.init.pause | dly_sel[i],
                # Control (assert LOADNs to use DDRDEL control)
                i_RLOADN   = C(0),
                i_RMOVE    = C(0),
                i_RDIR     = C(1),
                i_WLOADN   = C(0),
                i_WMOVE    = C(0),
                i_WDIR     = C(1),
                # Reads (generate shifted DQS clock for reads)
                i_READ     = Cat(dqs_re, dqs_re, dqs_re, dqs_re),
                i_RCLKSEL  = rdly,
                i_DQSIN    = dqs_i,
                o_DQSR90   = dqsr90,
                o_RPOINT   = rdpntr,
                o_WPOINT   = wrpntr,
                o_RVALID   = self.datavalid[i],
                o_RBURST   = burstdet,
                # Writes (generate shifted ECLK clock for writes)
                i_WSTEP    = C(0, 8),
                o_DQSW270  = dqsw270,
                o_DQSW0    = dqsw,
            )
            burstdet_d = Signal(name=f"dqs{i}_burstdet_d")
            m.d.sync += burstdet_d.eq(burstdet)
            with m.If(burstdet_clr_stb):
                m.d.sync += burstdet_seen[i].eq(0)
            with m.If(burstdet & ~burstdet_d):
                m.d.sync += burstdet_seen[i].eq(1)

            # DQS ------------------------------------------------------------------------------
            dqs_o     = Signal(name=f"dqs{i}_o")
            dqs_o_oen = Signal(name=f"dqs{i}_o_oen")
            m.submodules[f"dqs{i}_oser"] = Instance("OSER4_MEM",
                p_TCLK_SOURCE = "DQSW",
                p_TXCLK_POL   = 0b1,
                i_RESET = ResetSignal("sync"),
                i_PCLK  = ClockSignal("sync"),
                i_FCLK  = ClockSignal("sys2x"),
                i_TCLK  = dqsw,
                i_TX0   = ~(dqs_oe | dqs_postamble),
                i_TX1   = ~(dqs_oe | dqs_preamble),
                **{f"i_D{n}": C((0b1010 >> n) & 0b1) for n in range(4)},
                o_Q0    = dqs_o,
                o_Q1    = dqs_o_oen,
            )
            m.submodules[f"dqs{i}_iobuf"] = Instance("ELVDS_IOBUF",
                i_I    = dqs_o,
                i_OEN  = dqs_o_oen,
                o_O    = dqs_i,
                io_IO  = pads.dqs_p[i],
                io_IOB = pads.dqs_n[i],
            )

            # DM -------------------------------------------------------------------------------
            dm_o_data       = Signal(8, name=f"dm{i}_o_data")
            dm_o_data_d     = Signal(8, name=f"dm{i}_o_data_d")
            dm_o_data_muxed = Signal(4, name=f"dm{i}_o_data_muxed")
            dm_i = self.dm_remapping.get(i, i)
            for n in range(8):
                m.d.comb += dm_o_data[n].eq(
                    dfi_if.phases[n//4].wrdata_mask[n % 4*(databits//8) + dm_i])
            m.d.sync += dm_o_data_d.eq(dm_o_data)
            with m.Switch(bl8_chunk):
                with m.Case(0):
                    m.d.sync += dm_o_data_muxed.eq(dm_o_data[:4])
                with m.Case(1):
                    m.d.sync += dm_o_data_muxed.eq(dm_o_data_d[4:])
            m.submodules[f"dm{i}_oser"] = Instance("OSER4_MEM",
                p_TCLK_SOURCE = "DQSW270",
                p_TXCLK_POL   = 0b0,
                i_RESET = ResetSignal("sync"),
                i_PCLK  = ClockSignal("sync"),
                i_FCLK  = ClockSignal("sys2x"),
                i_TCLK  = dqsw270,
                **{f"i_TX{n}": C(0b0) for n in range(2)},
                **{f"i_D{n}": dm_o_data_muxed[n] for n in range(4)},
                o_Q0    = pads.dm[i],
            )

            # DQ -------------------------------------------------------------------------------
            for j in range(8*i, 8*(i+1)):
                dq_o            = Signal(name=f"dq{j}_o")
                dq_o_oen        = Signal(name=f"dq{j}_o_oen")
                dq_i            = Signal(name=f"dq{j}_i")
                dq_i_data       = Signal(8, name=f"dq{j}_i_data")
                dq_o_data       = Signal(8, name=f"dq{j}_o_data")
                dq_o_data_d     = Signal(8, name=f"dq{j}_o_data_d")
                dq_o_data_muxed = Signal(4, name=f"dq{j}_o_data_muxed")
                for n in range(8):
                    m.d.comb += dq_o_data[n].eq(dfi_if.phases[n//4].wrdata[n % 4*databits + j])
                m.d.sync += dq_o_data_d.eq(dq_o_data)
                with m.Switch(bl8_chunk):
                    with m.Case(0):
                        m.d.sync += dq_o_data_muxed.eq(dq_o_data[:4])
                    with m.Case(1):
                        m.d.sync += dq_o_data_muxed.eq(dq_o_data_d[4:])
                m.submodules[f"dq{j}_oser"] = Instance("OSER4_MEM",
                    p_TCLK_SOURCE = "DQSW270",
                    p_TXCLK_POL   = 0b0,
                    i_RESET = ResetSignal("sync"),
                    i_PCLK  = ClockSignal("sync"),
                    i_FCLK  = ClockSignal("sys2x"),
                    i_TCLK  = dqsw270,
                    i_TX0   = ~dq_oe,
                    i_TX1   = ~dq_oe,
                    **{f"i_D{n}": dq_o_data_muxed[n] for n in range(4)},
                    o_Q0    = dq_o,
                    o_Q1    = dq_o_oen,
                )
                dq_i_bitslip = BitSlip(4,
                    rst    = dly_sel[i] & bitslip_rst_stb,
                    slp    = dly_sel[i] & bitslip_stb,
                    cycles = 1)
                m.submodules[f"dq{j}_bitslip"] = dq_i_bitslip
                m.submodules[f"dq{j}_ides"] = Instance("IDES4_MEM",
                    i_RESET = ResetSignal("sync"),
                    i_PCLK  = ClockSignal("sync"),
                    i_FCLK  = ClockSignal("sys2x"),
                    i_ICLK  = dqsr90,
                    i_RADDR = rdpntr,
                    i_WADDR = wrpntr,
                    i_D     = dq_i,
                    i_CALIB = C(0),
                    **{f"o_Q{n}": dq_i_bitslip.i[n] for n in range(4)},
                )
                dq_i_bitslip_o_d = Signal(4, name=f"dq{j}_bitslip_o_d")
                m.d.sync += dq_i_bitslip_o_d.eq(dq_i_bitslip.o)
                m.d.comb += dq_i_data.eq(Cat(dq_i_bitslip_o_d, dq_i_bitslip.o))
                for n in range(8):
                    m.d.comb += dfi_if.phases[n//4].rddata[n % 4*databits + j].eq(dq_i_data[n])
                m.submodules[f"dq{j}_iobuf"] = Instance("IOBUF",
                    i_I   = dq_o,
                    i_OEN = dq_o_oen,
                    o_O   = dq_i,
                    io_IO = pads.dq[j],
                )

        # Read Control Path ------------------------------------------------------------------------
        rdtap = self.cl_sys_latency - 1

        # Delay line of read commands from the DFI interface. The taps control the DQS read
        # (internal read pulse of the DQSBUF); the delay output signals valid read data on DFI.
        # DQS read must be asserted 2 sys_clk cycles before the read data comes back.
        m.submodules.rddata_en = rddata_en = TappedDelayLine(
            signal = reduce(or_, [dfi_if.phases[i].rddata_en for i in range(nphases)]),
            ntaps  = self.settings.read_latency,
        )
        for phase in dfi_if.phases:
            m.d.comb += phase.rddata_valid.eq(rddata_en.output)
        m.d.comb += dqs_re.eq(rddata_en.taps[rdtap] | rddata_en.taps[rdtap + 1])

        # Write Control Path -----------------------------------------------------------------------
        wrtap = self.cwl_sys_latency - 1

        # Delay line of write commands from the DFI interface. The taps control DQ/DQS tristates
        # and select the DFI write data of the DRAM burst (halfrate: BL8 spans 2 sys_clk cycles).
        m.submodules.wrdata_en = wrdata_en = TappedDelayLine(
            signal = reduce(or_, [dfi_if.phases[i].wrdata_en for i in range(nphases)]),
            ntaps  = wrtap + 4,
        )

        def wtap(i):
            # wrdata_en delayed by i+1 cycles; i == -1 is the undelayed input.
            return wrdata_en.input if i < 0 else wrdata_en.taps[i]

        # The data selection (bl8_chunk) always follows litedram timing; only
        # the output enables are optionally extended one cycle earlier (see
        # early_write_oe in __init__).
        oe_from = wrtap - 1 if self.early_write_oe else wrtap
        m.d.comb += [
            dq_oe.eq(reduce(or_, [wtap(i) for i in range(oe_from, wrtap + 2)])),
            bl8_chunk.eq(wrdata_en.taps[wrtap]),
            dqs_oe.eq(dq_oe),
        ]

        # Write DQS Postamble/Preamble Control Path ------------------------------------------------
        # DQS Preamble 1 cycle before the first write, Postamble 1 cycle after the last write.
        m.d.comb += [
            dqs_preamble.eq(wtap(oe_from - 1) & ~wtap(oe_from)),
            dqs_postamble.eq(wrdata_en.taps[wrtap + 2] & ~wrdata_en.taps[wrtap + 1]),
        ]
        return m
