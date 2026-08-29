#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM Refresher."""

from amaranth.hdl import *
from amaranth.utils import ceil_log2, exact_log2

from lambda_dram.common import CommandRequestRW


def bits_for(n):
    return ceil_log2(n + 1)

# _TimelineExecuter --------------------------------------------------------------------------------

class _TimelineExecuter(Elaboratable):
    """Executes a timed sequence of DRAM commands (Migen ``timeline()`` equivalent).

    ``events`` is a list of ``(time, (a, ba, cas, ras, we))`` entries; each command
    is registered on the command outputs for exactly one cycle at ``time`` cycles
    after ``start`` (NOP otherwise). ``done`` pulses at the last event.
    """
    def __init__(self, abits, babits, events):
        self.events = events
        self.start = Signal()
        self.done  = Signal()

        # Registered command outputs (a/ba/cas/ras/we).
        self.a   = Signal(abits)
        self.ba  = Signal(babits)
        self.cas = Signal()
        self.ras = Signal()
        self.we  = Signal()

    def elaborate(self, platform):
        m = Module()
        lastevent = max(t for t, _ in self.events)

        # Default: NOP each cycle; timeline events below override.
        m.d.sync += [
            self.a.eq(0),
            self.ba.eq(0),
            self.cas.eq(0),
            self.ras.eq(0),
            self.we.eq(0),
            self.done.eq(0),
        ]

        counter = Signal(range(lastevent + 1))
        with m.If(counter != 0):
            m.d.sync += counter.eq(counter + 1)
            with m.If(counter == lastevent):
                m.d.sync += counter.eq(0)
        with m.Elif(self.start):
            m.d.sync += counter.eq(1)

        for t, (a, ba, cas, ras, we) in self.events:
            cond = (self.start & (counter == 0)) if t == 0 else (counter == t)
            with m.If(cond):
                m.d.sync += [
                    self.a.eq(a),
                    self.ba.eq(ba),
                    self.cas.eq(cas),
                    self.ras.eq(ras),
                    self.we.eq(we),
                ]
                if t == lastevent:
                    m.d.sync += self.done.eq(1)
        return m

# RefreshExecuter ----------------------------------------------------------------------------------

class RefreshExecuter(_TimelineExecuter):
    """Refresh Executer

    Execute the refresh sequence to the DRAM:
    - Send a "Precharge All" command
    - Wait tRP
    - Send an "Auto Refresh" command
    - Wait tRFC
    """
    def __init__(self, abits, babits, trp, trfc):
        super().__init__(abits, babits, events=[
            #             a      ba cas ras we
            (0,         (2**10,  0, 0,  1,  1)),  # Precharge All
            (trp,       (2**10,  0, 1,  1,  0)),  # Auto Refresh (a: all banks in
                                                  # LPDDR4/DDR5, ignored elsewhere)
            (trp + trfc, (0,     0, 0,  0,  0)),  # Done
        ])

# RefreshSequencer ---------------------------------------------------------------------------------

class RefreshSequencer(Elaboratable):
    """Sequence N refreshes to the DRAM."""
    def __init__(self, abits, babits, trp, trfc, postponing=1):
        self.start      = Signal()
        self.done       = Signal()
        self.postponing = postponing
        self.executer   = RefreshExecuter(abits, babits, trp, trfc)
        # Command outputs (aliases of the executer's).
        self.a   = self.executer.a
        self.ba  = self.executer.ba
        self.cas = self.executer.cas
        self.ras = self.executer.ras
        self.we  = self.executer.we

    def elaborate(self, platform):
        m = Module()
        m.submodules.executer = executer = self.executer

        count = Signal(bits_for(self.postponing), init=self.postponing - 1)
        with m.If(self.start):
            m.d.sync += count.eq(count.init)
        with m.Elif(executer.done):
            with m.If(count != 0):
                m.d.sync += count.eq(count - 1)

        m.d.comb += executer.start.eq(self.start | (count != 0))
        m.d.comb += self.done.eq(executer.done & (count == 0))
        return m

# RefreshTimer -------------------------------------------------------------------------------------

class RefreshTimer(Elaboratable):
    """Generate periodic pulses (tREFI period) to trigger DRAM refresh."""
    def __init__(self, trefi):
        self.trefi = trefi
        self.wait  = Signal()
        self.done  = Signal()
        self.count = Signal(bits_for(trefi))

    def elaborate(self, platform):
        m = Module()
        trefi = self.trefi
        done  = Signal()
        count = Signal(bits_for(trefi), init=trefi - 1)

        with m.If(self.wait & ~self.done):
            m.d.sync += count.eq(count - 1)
        with m.Else():
            m.d.sync += count.eq(count.init)

        m.d.comb += [
            done.eq(count == 0),
            self.done.eq(done),
            self.count.eq(count),
        ]
        return m

# RefreshPostponer ---------------------------------------------------------------------------------

class RefreshPostponer(Elaboratable):
    """Postpone N refresh requests and generate a request when N is reached."""
    def __init__(self, postponing=1):
        self.postponing = postponing
        self.req_i = Signal()
        self.req_o = Signal()

    def elaborate(self, platform):
        m = Module()
        count = Signal(bits_for(self.postponing), init=self.postponing - 1)
        m.d.sync += self.req_o.eq(0)
        with m.If(self.req_i):
            m.d.sync += count.eq(count - 1)
            with m.If(count == 0):
                m.d.sync += [
                    count.eq(count.init),
                    self.req_o.eq(1),
                ]
        return m

# ZQCSExecuter -------------------------------------------------------------------------------------

class ZQCSExecuter(_TimelineExecuter):
    """ZQ Short Calibration Executer

    Execute the ZQCS sequence to the DRAM:
    - Send a "Precharge All" command
    - Wait tRP
    - Send a "ZQ Short Calibration" command
    - Wait tZQCS
    """
    def __init__(self, abits, babits, trp, tzqcs):
        super().__init__(abits, babits, events=[
            #              a      ba cas ras we
            (0,          (2**10,  0, 0,  1,  1)),  # Precharge All
            (trp,        (0,      0, 0,  0,  1)),  # ZQ Short Calibration
            (trp + tzqcs, (0,     0, 0,  0,  0)),  # Done
        ])

# Refresher ----------------------------------------------------------------------------------------

class Refresher(Elaboratable):
    """Refresher

    Manage DRAM refresh.

    The DRAM needs to be periodically refreshed with a tREFI period to avoid data corruption.
    During a refresh, the controller sends a "Precharge All" command to close and precharge all
    rows and then sends an "Auto Refresh" command.

    Before executing the refresh, the Refresher advertises the Controller that a refresh should
    occur, this allows the Controller to finish the current transaction and block next
    transactions. Once all transactions are done, the Refresher can execute the refresh sequence
    and release the Controller.
    """
    def __init__(self, settings, clk_freq, zqcs_freq=1e0, postponing=1):
        assert postponing <= 8
        self.settings   = settings
        self.clk_freq   = clk_freq
        self.zqcs_freq  = zqcs_freq
        self.postponing = postponing
        abits  = settings.geom.addressbits
        babits = settings.geom.bankbits + exact_log2(settings.phy.nranks)
        self.cmd = CommandRequestRW(a=abits, ba=babits, name="refresh_cmd")

    def elaborate(self, platform):
        m = Module()
        settings   = self.settings
        cmd        = self.cmd
        postponing = self.postponing
        abits  = settings.geom.addressbits
        babits = settings.geom.bankbits + exact_log2(settings.phy.nranks)

        wants_refresh = Signal()
        wants_zqcs    = Signal()

        # Refresh Timer ----------------------------------------------------------------------------
        if settings.timing.tREFI < 100:  # FIXME: Reduce margin.
            raise ValueError("Clk/tREFI ratio too low, increase clk frequency or disable refresh.")
        m.submodules.timer = timer = RefreshTimer(settings.timing.tREFI)
        m.d.comb += timer.wait.eq(~timer.done)

        # Refresh Postponer ------------------------------------------------------------------------
        m.submodules.postponer = postponer = RefreshPostponer(postponing)
        m.d.comb += postponer.req_i.eq(timer.done)
        m.d.comb += wants_refresh.eq(postponer.req_o)

        # Refresh Sequencer ------------------------------------------------------------------------
        m.submodules.sequencer = sequencer = RefreshSequencer(
            abits, babits, settings.timing.tRP, settings.timing.tRFC, postponing)

        zqcs_executer = None
        if settings.timing.tZQCS is not None:
            # ZQCS Timer ---------------------------------------------------------------------------
            m.submodules.zqcs_timer = zqcs_timer = RefreshTimer(int(self.clk_freq/self.zqcs_freq))
            m.d.comb += wants_zqcs.eq(zqcs_timer.done)

            # ZQCS Executer ------------------------------------------------------------------------
            m.submodules.zqcs_executer = zqcs_executer = ZQCSExecuter(
                abits, babits, settings.timing.tRP, settings.timing.tZQCS)
            m.d.comb += zqcs_timer.wait.eq(~zqcs_executer.done)

        # Command output mux (sequencer by default, ZQCS executer in DO-ZQCS state) ----------------
        in_zqcs = Signal()
        if zqcs_executer is not None:
            m.d.comb += [
                cmd.a.eq  (Mux(in_zqcs, zqcs_executer.a,   sequencer.a)),
                cmd.ba.eq (Mux(in_zqcs, zqcs_executer.ba,  sequencer.ba)),
                cmd.cas.eq(Mux(in_zqcs, zqcs_executer.cas, sequencer.cas)),
                cmd.ras.eq(Mux(in_zqcs, zqcs_executer.ras, sequencer.ras)),
                cmd.we.eq (Mux(in_zqcs, zqcs_executer.we,  sequencer.we)),
            ]
        else:
            m.d.comb += [
                cmd.a.eq(sequencer.a),
                cmd.ba.eq(sequencer.ba),
                cmd.cas.eq(sequencer.cas),
                cmd.ras.eq(sequencer.ras),
                cmd.we.eq(sequencer.we),
            ]

        # Refresh FSM ------------------------------------------------------------------------------
        with m.FSM() as fsm:
            with m.State("IDLE"):
                if settings.with_refresh:
                    with m.If(wants_refresh):
                        m.next = "WAIT-BANK-MACHINES"
            with m.State("WAIT-BANK-MACHINES"):
                m.d.comb += cmd.valid.eq(1)
                with m.If(cmd.ready):
                    m.d.comb += sequencer.start.eq(1)
                    m.next = "DO-REFRESH"
            if settings.timing.tZQCS is None:
                with m.State("DO-REFRESH"):
                    m.d.comb += cmd.valid.eq(1)
                    with m.If(sequencer.done):
                        m.d.comb += [
                            cmd.valid.eq(0),
                            cmd.last.eq(1),
                        ]
                        m.next = "IDLE"
            else:
                with m.State("DO-REFRESH"):
                    m.d.comb += cmd.valid.eq(1)
                    with m.If(sequencer.done):
                        with m.If(wants_zqcs):
                            m.d.comb += zqcs_executer.start.eq(1)
                            m.next = "DO-ZQCS"
                        with m.Else():
                            m.d.comb += [
                                cmd.valid.eq(0),
                                cmd.last.eq(1),
                            ]
                            m.next = "IDLE"
                with m.State("DO-ZQCS"):
                    m.d.comb += in_zqcs.eq(1)
                    m.d.comb += cmd.valid.eq(1)
                    with m.If(zqcs_executer.done):
                        m.d.comb += [
                            cmd.valid.eq(0),
                            cmd.last.eq(1),
                        ]
                        m.next = "IDLE"
        return m
