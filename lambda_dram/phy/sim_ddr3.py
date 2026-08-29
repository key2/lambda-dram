#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Pin-level DDR3 simulation PHY (1:4).

This PHY serializes the DFI interface to real DDR3 pins for simulation against
a behavioral DRAM model (e.g. the Micron ``ddr3.v`` model), at DFI 1:4 rate
(sys clock 1/4 of the DRAM clock).

It is *not* synthesizable: all serialization runs in a ``sys16x`` clock domain
(16x the sys clock, 4 ticks per DRAM clock), which provides quarter-DRAM-cycle
phase resolution:

- Commands are stable for 4 ticks with the CK rising edge centered.
- Write DQS is edge-aligned to CK (tDQSS=0), with a 1*tCK preamble and
  0.75*tCK postamble; DQ is center-aligned to DQS (+-0.625ns eye at DDR3-800).
- Read data is sampled with a fixed latency of CL DRAM cycles plus a quarter
  cycle after each expected DQ transition (the DRAM drives edge-aligned).

The sys16x domain aligns itself to the sys domain with a marker toggle; drive
sys16x with a small phase offset (e.g. 200ps) after sys so that marker
sampling is deterministic in event-driven simulators.

Timing summary (DFI cycles): commands of DFI phase p are latched by the DRAM
at CK edge ``4p+3`` ticks into the same DFI cycle. ``write_latency`` is 1,
``read_latency`` is computed from CL/rdphase.
"""

import math
from functools import reduce
from operator import or_

from amaranth.hdl import *
from amaranth.utils import exact_log2

from lambda_dram.common import (PhySettings, get_default_cl_cwl, get_sys_latency, get_sys_phase)
from lambda_dram import dfi

# Schedule length (ticks). Must cover the worst-case offset:
#   writes: 4*3+3 + 4*CWL + 17 ; reads: 4*3+3 + 4*CL + 16.
SCHED_LEN = 64


class SimDDR3PHY(Elaboratable):
    """DDR3 pin-level PHY for simulation (single rank).

    Pads (all plain signals; wrap DQ/DQS/DM with tristates in the sim glue):
    ck/ck_n, reset_n, cke, odt, cs_n, ras_n, cas_n, we_n, ba, a,
    dq_o/dq_oe/dq_i, dqs_o/dqs_oe (dqs_n = ~dqs_o), dm_o.
    """
    def __init__(self, module, sys_clk_freq=100e6):
        self.module   = module
        self.sys_clk_freq = sys_clk_freq

        addressbits = module.geom_settings.addressbits
        bankbits    = module.geom_settings.bankbits
        databits    = 16  # x16 chip
        nphases     = 4

        tck = 2/(2*nphases*sys_clk_freq)
        cl, cwl = get_default_cl_cwl("DDR3", tck)
        cl_sys_latency  = get_sys_latency(nphases, cl)
        cwl_sys_latency = get_sys_latency(nphases, cwl)
        rdphase = get_sys_phase(nphases, cl_sys_latency, cl)
        wrphase = get_sys_phase(nphases, cwl_sys_latency, cwl)

        self.cl, self.cwl = cl, cwl
        self.rdphase, self.wrphase = rdphase, wrphase

        # Last read sample tick (relative to the DFI cycle of the command), then +1 sys
        # cycle for the sys-domain capture register.
        last_sample = 4*rdphase + 3 + 4*cl + 1 + 14
        read_latency  = last_sample//16 + 1
        write_latency = cwl_sys_latency - 1

        # DQ output must start at tick >= 1 relative to the wrdata capture edge.
        assert 4*0 + 3 + 4*cwl - 16 - 1 - 1 - 4 >= 1, \
            "CWL too small for this serialization scheme"
        # The schedules are SCHED_LEN ticks long; the last read sample and the write
        # postamble must fit or bits would be silently truncated (C(pat, L) masks).
        assert 4*(nphases - 1) + 3 + 4*cl + 1 + 14 < SCHED_LEN, \
            f"CL={cl} exceeds the read sample schedule (increase SCHED_LEN)"
        assert 4*(nphases - 1) + 3 + 4*cwl - 16 + 1 + 17 < SCHED_LEN, \
            f"CWL={cwl} exceeds the write schedule (increase SCHED_LEN)"

        self.settings = PhySettings(
            phytype       = "SimDDR3PHY",
            memtype       = "DDR3",
            databits      = databits,
            dfi_databits  = 2*databits,
            nphases       = nphases,
            rdphase       = rdphase,
            wrphase       = wrphase,
            cl            = cl,
            cwl           = cwl,
            read_latency  = read_latency,
            write_latency = write_latency,
        )

        self.dfi = dfi.Interface(
            addressbits = addressbits,
            bankbits    = bankbits,
            nranks      = 1,
            databits    = 2*databits,
            nphases     = nphases)

        # Pads ------------------------------------------------------------------------------------
        # Note: behavioral DRAM models (e.g. Micron ddr3.v) sample inputs on
        # *transitions*; pads that would otherwise be constant from t=0 get
        # inverted initial values so that they transition once at startup.
        self.ck      = Signal(name="ddram_ck")
        self.ck_n    = Signal(name="ddram_ck_n")
        self.reset_n = Signal(init=1, name="ddram_reset_n")  # -> 0 after reset release
        self.cke     = Signal(init=1, name="ddram_cke")      # -> 0 after reset release
        self.odt     = Signal(init=1, name="ddram_odt")      # -> 0 after reset release
        self.cs_n    = Signal(init=0, name="ddram_cs_n")     # -> 1 at first sys16x edge
        self.ras_n   = Signal(init=0, name="ddram_ras_n")
        self.cas_n   = Signal(init=0, name="ddram_cas_n")
        self.we_n    = Signal(init=0, name="ddram_we_n")
        self.ba      = Signal(bankbits, name="ddram_ba")
        self.a       = Signal(addressbits, name="ddram_a")
        self.dq_o    = Signal(databits, name="ddram_dq_o")
        self.dq_oe   = Signal(name="ddram_dq_oe")
        self.dq_i    = Signal(databits, name="ddram_dq_i")
        self.dqs_o   = Signal(name="ddram_dqs_o")
        self.dqs_oe  = Signal(name="ddram_dqs_oe")
        self.dm_o    = Signal(databits//8, name="ddram_dm_o")

    def elaborate(self, platform):
        m = Module()
        dfi_if   = self.dfi
        nphases  = self.settings.nphases
        databits = self.settings.databits
        cl, cwl  = self.cl, self.cwl
        L        = SCHED_LEN

        # sys <-> sys16x alignment ------------------------------------------------------------------
        marker = Signal()
        m.d.sync += marker.eq(~marker)

        marker_prev = Signal()
        m.d.sys16x += marker_prev.eq(marker)
        capture = Signal()
        m.d.comb += capture.eq(marker != marker_prev)  # true at the tick-0 edge

        tick = Signal(4)
        with m.If(capture):
            m.d.sys16x += tick.eq(0)
        with m.Else():
            m.d.sys16x += tick.eq(tick + 1)

        # DFI shadow capture ------------------------------------------------------------------------
        # Captured at the tick-0 edge; stable for the 16 following ticks.
        sh_cs_n  = [Signal(name=f"sh_cs_n{p}", init=1) for p in range(nphases)]
        sh_ras_n = [Signal(name=f"sh_ras_n{p}", init=1) for p in range(nphases)]
        sh_cas_n = [Signal(name=f"sh_cas_n{p}", init=1) for p in range(nphases)]
        sh_we_n  = [Signal(name=f"sh_we_n{p}", init=1) for p in range(nphases)]
        sh_ba    = [Signal.like(dfi_if.phases[0].bank, name=f"sh_ba{p}") for p in range(nphases)]
        sh_a     = [Signal.like(dfi_if.phases[0].address, name=f"sh_a{p}") for p in range(nphases)]

        with m.If(capture):
            for p, phase in enumerate(dfi_if.phases):
                m.d.sys16x += [
                    sh_cs_n[p].eq(phase.cs_n),
                    sh_ras_n[p].eq(phase.ras_n),
                    sh_cas_n[p].eq(phase.cas_n),
                    sh_we_n[p].eq(phase.we_n),
                    sh_ba[p].eq(phase.bank),
                    sh_a[p].eq(phase.address),
                ]
            m.d.sys16x += [
                self.reset_n.eq(dfi_if.phases[0].reset_n),
                self.cke.eq(dfi_if.phases[0].cke),
                self.odt.eq(dfi_if.phases[0].odt),
            ]

        # Clock + command serialization ---------------------------------------------------------------
        # Value for the next tick cycle k+1 is assigned at each edge based on `tick` (== k).
        # CK is high during cycles with (k mod 4) in {3, 0}: posedges at ticks 3,7,11,15.
        m.d.sys16x += [
            self.ck.eq(tick[1]),
            self.ck_n.eq(~tick[1]),
        ]
        # Command window of phase p covers cycles [4p+1, 4p+4]; select phase with tick[2:4].
        psel = Signal(2)
        m.d.comb += psel.eq(tick[2:4])
        m.d.sys16x += [
            self.cs_n.eq(Array(sh_cs_n)[psel]),
            self.ras_n.eq(Array(sh_ras_n)[psel]),
            self.cas_n.eq(Array(sh_cas_n)[psel]),
            self.we_n.eq(Array(sh_we_n)[psel]),
            self.ba.eq(Array(sh_ba)[psel]),
            self.a.eq(Array(sh_a)[psel]),
        ]

        # Write datapath ------------------------------------------------------------------------------
        # wrdata_en on phase p at DFI cycle W; wrdata is captured one sys cycle later (write_latency=1)
        # and scheduled: first DQS rising edge at tick 4p+3+4*CWL relative to cycle W tick 0.
        pending_wr = [Signal(name=f"pending_wr{p}") for p in range(nphases)]
        with m.If(capture):
            for p, phase in enumerate(dfi_if.phases):
                m.d.sys16x += pending_wr[p].eq(phase.wrdata_en)

        # Schedules (shift registers, one bit/lane per tick).
        dqs_val_sr = Signal(L)
        dqs_oe_sr  = Signal(L)
        dq_oe_sr   = Signal(L)
        dq_sr      = Signal(L*databits)
        dm_sr      = Signal(L*(databits//8))

        # Build OR-in patterns for each phase (separate contribution signals, ORed together).
        dqs_val_new = Signal(L)
        dqs_oe_new  = Signal(L)
        dq_oe_new   = Signal(L)
        dq_new      = Signal(L*databits)
        dm_new      = Signal(L*(databits//8))

        # Full DFI write word (8 beats x 16 bits) and mask, direct from DFI (at capture edge).
        wr_word = Signal(8*databits)
        wr_mask = Signal(8*(databits//8))
        m.d.comb += [
            wr_word.eq(Cat(*[phase.wrdata for phase in dfi_if.phases])),
            wr_mask.eq(Cat(*[phase.wrdata_mask for phase in dfi_if.phases])),
        ]

        dqs_val_parts, dqs_oe_parts, dq_oe_parts = [], [], []
        dq_parts, dm_parts = [], []
        for p in range(nphases):
            # Offsets relative to the wrdata capture edge (one sys cycle after wrdata_en).
            # The burst is shifted one tick (0.25*tCK) late so that every DQS edge falls
            # strictly inside a CK half-period (tDQSS = +0.25 tCK, at the JEDEC limit);
            # exact DQS/CK edge coincidence causes event-order ambiguity in behavioral
            # models (expectation flags checked at CK edges would race the DQS edges).
            e_dqs = 4*p + 3 + 4*cwl - 16 + 1

            trigger = Signal(name=f"wr_trigger{p}")
            m.d.comb += trigger.eq(capture & pending_wr[p])

            # DQS toggling: high half-cycles (rising edges at e_dqs + 4j).
            val = 0
            for j in range(4):
                val |= 0b11 << (e_dqs + 4*j)
            # DQS driven from preamble to postamble.
            oe = 0
            for k in range(e_dqs - 4, e_dqs + 17):
                oe |= 1 << k
            # DQ beats: beat i during [e_dqs - 1 + 2i, +2).
            dqoe = 0
            for i in range(8):
                dqoe |= 0b11 << (e_dqs - 1 + 2*i)

            dqs_val_parts.append(Mux(trigger, C(val, L), 0))
            dqs_oe_parts.append(Mux(trigger, C(oe, L), 0))
            dq_oe_parts.append(Mux(trigger, C(dqoe, L), 0))

            # Data/mask beats placed at their tick positions (beat i spans 2 ticks).
            dq_part = Signal(L*databits, name=f"dq_part{p}")
            dm_part = Signal(L*(databits//8), name=f"dm_part{p}")
            with m.If(trigger):
                for i in range(8):
                    beat = wr_word[i*databits:(i+1)*databits]
                    mask = wr_mask[i*(databits//8):(i+1)*(databits//8)]
                    for k in range(2):
                        pos = e_dqs - 1 + 2*i + k
                        m.d.comb += dq_part[pos*databits:(pos+1)*databits].eq(beat)
                        m.d.comb += dm_part[pos*(databits//8):(pos+1)*(databits//8)].eq(mask)
            dq_parts.append(dq_part)
            dm_parts.append(dm_part)

        m.d.comb += [
            dqs_val_new.eq(reduce(or_, dqs_val_parts)),
            dqs_oe_new.eq(reduce(or_, dqs_oe_parts)),
            dq_oe_new.eq(reduce(or_, dq_oe_parts)),
            dq_new.eq(reduce(or_, dq_parts)),
            dm_new.eq(reduce(or_, dm_parts)),
        ]

        # Shift + OR-in; pads take the next bit (lane 1).
        dqs_val_next = Signal(L)
        dqs_oe_next  = Signal(L)
        dq_oe_next   = Signal(L)
        dq_next      = Signal(L*databits)
        dm_next      = Signal(L*(databits//8))
        m.d.comb += [
            dqs_val_next.eq((dqs_val_sr >> 1) | dqs_val_new),
            dqs_oe_next.eq((dqs_oe_sr >> 1) | dqs_oe_new),
            dq_oe_next.eq((dq_oe_sr >> 1) | dq_oe_new),
            dq_next.eq((dq_sr >> databits) | dq_new),
            dm_next.eq((dm_sr >> (databits//8)) | dm_new),
        ]
        m.d.sys16x += [
            dqs_val_sr.eq(dqs_val_next),
            dqs_oe_sr.eq(dqs_oe_next),
            dq_oe_sr.eq(dq_oe_next),
            dq_sr.eq(dq_next),
            dm_sr.eq(dm_next),
            self.dqs_o.eq(dqs_val_next[0]),
            self.dqs_oe.eq(dqs_oe_next[0]),
            self.dq_oe.eq(dq_oe_next[0]),
            self.dq_o.eq(dq_next[:databits]),
            self.dm_o.eq(dm_next[:databits//8]),
        ]

        # Read datapath -------------------------------------------------------------------------------
        # rddata_en on phase p at DFI cycle R: DRAM drives beats edge-aligned starting at CK edge
        # 4p+3+4*CL; sample each beat a quarter DRAM cycle after its transition.
        rd_sample_sr  = Signal(L)
        rd_sample_new = Signal(L)
        rd_parts = []
        for p in range(nphases):
            base = 4*p + 3 + 4*cl + 1
            pat = 0
            for i in range(8):
                pat |= 1 << (base + 2*i)
            rd_parts.append(Mux(capture & dfi_if.phases[p].rddata_en, C(pat, L), 0))
        m.d.comb += rd_sample_new.eq(reduce(or_, rd_parts))
        rd_sample_next = Signal(L)
        m.d.comb += rd_sample_next.eq((rd_sample_sr >> 1) | rd_sample_new)
        m.d.sys16x += rd_sample_sr.eq(rd_sample_next)

        rd_beat   = Signal(3)
        rd_word   = Signal(8*databits)
        rd_full   = Signal(8*databits)  # completed word (stable for >= 1 sys cycle)
        rd_toggle = Signal()
        # Sample at edges where the current shift register bit 1 is set.
        with m.If(rd_sample_sr[1]):
            m.d.sys16x += rd_beat.eq(rd_beat + 1)
            with m.Switch(rd_beat):
                for i in range(8):
                    with m.Case(i):
                        m.d.sys16x += rd_word[i*databits:(i+1)*databits].eq(self.dq_i)
            with m.If(rd_beat == 7):
                m.d.sys16x += [
                    rd_full.eq(Cat(rd_word[:7*databits], self.dq_i)),
                    rd_toggle.eq(~rd_toggle),
                ]

        # Transfer to sys domain: full word presented for exactly one sys cycle.
        rd_toggle_ff  = Signal()
        rd_toggle_ff2 = Signal()
        rd_word_sys   = Signal(8*databits)
        m.d.sync += [
            rd_toggle_ff.eq(rd_toggle),
            rd_toggle_ff2.eq(rd_toggle_ff),
            rd_word_sys.eq(rd_full),
        ]
        rd_valid = Signal()
        m.d.comb += rd_valid.eq(rd_toggle_ff != rd_toggle_ff2)
        for p, phase in enumerate(dfi_if.phases):
            m.d.comb += [
                phase.rddata.eq(rd_word_sys[p*2*databits:(p+1)*2*databits]),
                phase.rddata_valid.eq(rd_valid),
            ]
        return m
