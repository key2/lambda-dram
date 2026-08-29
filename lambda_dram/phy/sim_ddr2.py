#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Pin-level DDR2 simulation PHY (1:2).

Serializes the DFI interface to DDR2 pins for simulation against a behavioral
DRAM model (e.g. the Micron ``ddr2.v`` model). Same architecture as
``sim_ddr3.SimDDR3PHY`` (see there for the sys16x alignment scheme), with:

- 2 DFI phases, 8 sys16x ticks per DRAM clock (DDR2-400 at 100 MHz sys).
- BL4 bursts (4 beats over 2 DRAM clocks; the DFI word is 4 x databits).
- Command window of 8 ticks with the CK rising edge centered.
- Write DQS bursts shifted 1 tick (=tCK/8) late (tDQSS within +-0.25 tCK).
- Reads sampled a quarter DRAM cycle after each expected transition.
"""

import math
from functools import reduce
from operator import or_

from amaranth.hdl import *

from lambda_dram.common import (PhySettings, get_default_cl_cwl, get_sys_latency, get_sys_phase)
from lambda_dram import dfi

SCHED_LEN = 96
TPC       = 8   # sys16x ticks per DRAM clock (16 ticks per sys cycle / 2 phases)


class SimDDR2PHY(Elaboratable):
    """DDR2 pin-level PHY for simulation (single rank, x16)."""
    def __init__(self, module, sys_clk_freq=100e6):
        self.module = module
        self.sys_clk_freq = sys_clk_freq

        addressbits = module.geom_settings.addressbits
        bankbits    = module.geom_settings.bankbits
        databits    = 16
        nphases     = 2

        tck = 2/(2*nphases*sys_clk_freq)
        cl, cwl = get_default_cl_cwl("DDR2", tck)
        cl_sys_latency  = get_sys_latency(nphases, cl)
        cwl_sys_latency = get_sys_latency(nphases, cwl)
        rdphase = get_sys_phase(nphases, cl_sys_latency, cl)
        wrphase = get_sys_phase(nphases, cwl_sys_latency, cwl)

        self.cl, self.cwl = cl, cwl
        self.rdphase, self.wrphase = rdphase, wrphase

        # Last read sample tick (relative to the command's DFI cycle), +1 sys cycle
        # for the sys-domain capture.
        last_sample = TPC*rdphase + TPC//2 + 1 + TPC*cl + (TPC//2)*3 + TPC//4
        read_latency  = last_sample//16 + 1
        write_latency = 1  # wrdata is captured one sys cycle after wrdata_en

        # Schedule range checks (all offsets must fit in SCHED_LEN).
        assert TPC*(nphases-1) + TPC//2 + 1 + TPC*cl + (TPC//2)*3 + TPC//4 < SCHED_LEN
        assert TPC*(nphases-1) + TPC//2 + 1 + TPC*cwl - 16 + 1 + 2*TPC + TPC//2 < SCHED_LEN
        # The earliest scheduled bit (DQS preamble start, e_dqs - TPC/2) must be at
        # tick >= 1 relative to the wrdata capture edge.
        assert TPC*0 + TPC//2 + 1 + TPC*cwl - 16 + 1 - TPC//2 >= 1, \
            "CWL too small for this serialization scheme"

        self.settings = PhySettings(
            phytype       = "SimDDR2PHY",
            memtype       = "DDR2",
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

        # Pads (inverted initial values so behavioral models see a transition).
        self.ck      = Signal(name="ddram_ck")
        self.ck_n    = Signal(name="ddram_ck_n")
        self.cke     = Signal(init=1, name="ddram_cke")
        self.odt     = Signal(init=1, name="ddram_odt")
        self.cs_n    = Signal(init=0, name="ddram_cs_n")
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
        beats    = 4  # BL4

        # sys <-> sys16x alignment (same scheme as SimDDR3PHY) --------------------------------------
        marker = Signal()
        m.d.sync += marker.eq(~marker)

        marker_prev = Signal()
        m.d.sys16x += marker_prev.eq(marker)
        capture = Signal()
        m.d.comb += capture.eq(marker != marker_prev)

        tick = Signal(4)
        with m.If(capture):
            m.d.sys16x += tick.eq(0)
        with m.Else():
            m.d.sys16x += tick.eq(tick + 1)

        # DFI shadow capture -------------------------------------------------------------------------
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
                self.cke.eq(dfi_if.phases[0].cke),
                self.odt.eq(dfi_if.phases[0].odt),
            ]

        # Clock + command serialization --------------------------------------------------------------
        # Command window of phase p: cycles [8p+1, 8p+8]; CK posedge at edge 8p+5.
        # CK is high during cycles with (k mod 8) in {5,6,7,0}.
        ck_next = Signal()
        next_tick = Signal(4)
        m.d.comb += next_tick.eq(tick + 1)
        m.d.comb += ck_next.eq((next_tick[0:3] >= 5) | (next_tick[0:3] == 0))
        m.d.sys16x += [
            self.ck.eq(ck_next),
            self.ck_n.eq(~ck_next),
        ]
        psel = Signal(1)
        m.d.comb += psel.eq(tick[3])  # phase = tick // 8
        m.d.sys16x += [
            self.cs_n.eq(Array(sh_cs_n)[psel]),
            self.ras_n.eq(Array(sh_ras_n)[psel]),
            self.cas_n.eq(Array(sh_cas_n)[psel]),
            self.we_n.eq(Array(sh_we_n)[psel]),
            self.ba.eq(Array(sh_ba)[psel]),
            self.a.eq(Array(sh_a)[psel]),
        ]

        # Write datapath ------------------------------------------------------------------------------
        pending_wr = [Signal(name=f"pending_wr{p}") for p in range(nphases)]
        with m.If(capture):
            for p, phase in enumerate(dfi_if.phases):
                m.d.sys16x += pending_wr[p].eq(phase.wrdata_en)

        dqs_val_sr = Signal(L)
        dqs_oe_sr  = Signal(L)
        dq_oe_sr   = Signal(L)
        dq_sr      = Signal(L*databits)
        dm_sr      = Signal(L*(databits//8))

        dqs_val_new = Signal(L)
        dqs_oe_new  = Signal(L)
        dq_oe_new   = Signal(L)
        dq_new      = Signal(L*databits)
        dm_new      = Signal(L*(databits//8))

        # Full DFI write word (4 beats x 16 bits) and mask.
        wr_word = Signal(beats*databits)
        wr_mask = Signal(beats*(databits//8))
        m.d.comb += [
            wr_word.eq(Cat(*[phase.wrdata for phase in dfi_if.phases])),
            wr_mask.eq(Cat(*[phase.wrdata_mask for phase in dfi_if.phases])),
        ]

        half = TPC//2     # half DRAM cycle (beat duration)
        quarter = TPC//4  # quarter DRAM cycle

        dqs_val_parts, dqs_oe_parts, dq_oe_parts = [], [], []
        dq_parts, dm_parts = [], []
        for p in range(nphases):
            # First DQS rising edge, relative to the wrdata capture edge (one sys
            # cycle after wrdata_en). Shifted 1 tick late to keep DQS edges
            # strictly inside CK half-periods (tDQSS = +tCK/8).
            e_dqs = TPC*p + TPC//2 + 1 + TPC*cwl - 16 + 1

            trigger = Signal(name=f"wr_trigger{p}")
            m.d.comb += trigger.eq(capture & pending_wr[p])

            # DQS toggling: high half-cycles (rising edges at e_dqs + TPC*j), 2 CK.
            val = 0
            for j in range(beats//2):
                val |= (2**half - 1) << (e_dqs + TPC*j)
            # DQS driven from preamble (tCK/2 low) to postamble (tCK/2 low after
            # the last falling edge).
            oe = 0
            for k in range(e_dqs - half, e_dqs + TPC*(beats//2)):
                oe |= 1 << k
            # DQ beats: beat i during [e_dqs - quarter + half*i, +half).
            dqoe = 0
            for i in range(beats):
                dqoe |= (2**half - 1) << (e_dqs - quarter + half*i)

            dqs_val_parts.append(Mux(trigger, C(val, L), 0))
            dqs_oe_parts.append(Mux(trigger, C(oe, L), 0))
            dq_oe_parts.append(Mux(trigger, C(dqoe, L), 0))

            dq_part = Signal(L*databits, name=f"dq_part{p}")
            dm_part = Signal(L*(databits//8), name=f"dm_part{p}")
            with m.If(trigger):
                for i in range(beats):
                    beat = wr_word[i*databits:(i+1)*databits]
                    mask = wr_mask[i*(databits//8):(i+1)*(databits//8)]
                    for k in range(half):
                        pos = e_dqs - quarter + half*i + k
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
        rd_sample_sr  = Signal(L)
        rd_sample_new = Signal(L)
        rd_parts = []
        for p in range(nphases):
            base = TPC*p + TPC//2 + 1 + TPC*cl + quarter
            pat = 0
            for i in range(beats):
                pat |= 1 << (base + half*i)
            rd_parts.append(Mux(capture & dfi_if.phases[p].rddata_en, C(pat, L), 0))
        m.d.comb += rd_sample_new.eq(reduce(or_, rd_parts))
        rd_sample_next = Signal(L)
        m.d.comb += rd_sample_next.eq((rd_sample_sr >> 1) | rd_sample_new)
        m.d.sys16x += rd_sample_sr.eq(rd_sample_next)

        rd_beat   = Signal(2)
        rd_word   = Signal(beats*databits)
        rd_full   = Signal(beats*databits)
        rd_toggle = Signal()
        with m.If(rd_sample_sr[1]):
            m.d.sys16x += rd_beat.eq(rd_beat + 1)
            with m.Switch(rd_beat):
                for i in range(beats):
                    with m.Case(i):
                        m.d.sys16x += rd_word[i*databits:(i+1)*databits].eq(self.dq_i)
            with m.If(rd_beat == beats - 1):
                m.d.sys16x += [
                    rd_full.eq(Cat(rd_word[:(beats-1)*databits], self.dq_i)),
                    rd_toggle.eq(~rd_toggle),
                ]

        rd_toggle_ff  = Signal()
        rd_toggle_ff2 = Signal()
        rd_word_sys   = Signal(beats*databits)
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
