#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2018 John Sully <john@csquare.ca>
# SPDX-License-Identifier: BSD-2-Clause

"""Multiplexer: multiplexes command requests from BankMachines (and the Refresher) to DFI."""

import math
from functools import reduce
from operator import or_, and_

from amaranth.hdl import *
from amaranth.utils import ceil_log2, exact_log2

from lambda_dram.common import CommandRequest, CommandRequestRW, tXXDController, tFAWController

# RoundRobin ---------------------------------------------------------------------------------------

class RoundRobin(Elaboratable):
    """Round-robin arbiter (Migen ``RoundRobin`` with ``SP_CE`` equivalent).

    ``grant`` only updates when ``ce`` is asserted.
    """
    def __init__(self, n):
        self.n       = n
        self.request = Signal(n)
        self.grant   = Signal(range(max(n, 2)))
        self.ce      = Signal()

    def elaborate(self, platform):
        m = Module()
        n = self.n
        if n == 1:
            m.d.comb += self.grant.eq(0)
            return m
        with m.If(self.ce):
            with m.Switch(self.grant):
                for i in range(n):
                    with m.Case(i):
                        # Priority to the next requester after the current grant (cyclic).
                        for j in reversed(range(i+1, i+n)):
                            t = j % n
                            with m.If(self.request[t]):
                                m.d.sync += self.grant.eq(t)
        return m

# _CommandChooser ----------------------------------------------------------------------------------

class _CommandChooser(Elaboratable):
    """Arbitrates between requests, filtering them based on their type

    Uses RoundRobin to choose current request, filters requests based on
    ``want_*`` signals.

    Parameters
    ----------
    requests : [CommandRequestRW, ...]
        Request streams to consider for arbitration.

    Attributes
    ----------
    want_reads : Signal, in
        Consider read requests
    want_writes : Signal, in
        Consider write requests
    want_cmds : Signal, in
        Consider command requests (without ACT)
    want_activates : Signal, in
        Also consider ACT commands
    cmd : CommandRequestRW
        Currently selected request stream (when ~cmd.valid, cas/ras/we are 0)
    req_ready : Signal(n), out
        Per-request ready strobes (ORed with other choosers by the parent).
    """
    def __init__(self, requests, name="choose"):
        self.requests       = requests
        self.want_reads     = Signal(name=f"{name}_want_reads")
        self.want_writes    = Signal(name=f"{name}_want_writes")
        self.want_cmds      = Signal(name=f"{name}_want_cmds")
        self.want_activates = Signal(name=f"{name}_want_activates")

        a  = len(requests[0].a)
        ba = len(requests[0].ba)

        # cas/ras/we are 0 when valid is inactive
        self.cmd = CommandRequestRW(a, ba, name=f"{name}_cmd")
        self.req_ready = Signal(len(requests), name=f"{name}_req_ready")

    def elaborate(self, platform):
        m = Module()
        requests = self.requests
        cmd = self.cmd
        n = len(requests)

        valids = Signal(n)
        for i, request in enumerate(requests):
            is_act_cmd = request.ras & ~request.cas & ~request.we
            command = request.is_cmd & self.want_cmds & (~is_act_cmd | self.want_activates)
            read  = request.is_read == self.want_reads
            write = request.is_write == self.want_writes
            m.d.comb += valids[i].eq(request.valid & (command | (read & write)))

        m.submodules.arbiter = arbiter = RoundRobin(n)
        choices = Array(valids[i] for i in range(n))
        m.d.comb += [
            arbiter.request.eq(valids),
            cmd.valid.eq(choices[arbiter.grant]),
        ]

        for name in ["a", "ba", "is_read", "is_write", "is_cmd"]:
            choices = Array(getattr(req, name) for req in requests)
            m.d.comb += getattr(cmd, name).eq(choices[arbiter.grant])

        for name in ["cas", "ras", "we"]:
            # we should only assert those signals when valid is 1
            choices = Array(getattr(req, name) for req in requests)
            with m.If(cmd.valid):
                m.d.comb += getattr(cmd, name).eq(choices[arbiter.grant])

        for i, request in enumerate(requests):
            with m.If(cmd.valid & cmd.ready & (arbiter.grant == i)):
                m.d.comb += self.req_ready[i].eq(1)

        # Arbitrate if a command is being accepted or if the command is not valid to ensure a valid
        # command is selected when cmd.ready goes high.
        m.d.comb += arbiter.ce.eq(cmd.ready | ~cmd.valid)
        return m

    # helpers
    def accept(self):
        return self.cmd.valid & self.cmd.ready

    def activate(self):
        return self.cmd.ras & ~self.cmd.cas & ~self.cmd.we

    def write(self):
        return self.cmd.is_write

    def read(self):
        return self.cmd.is_read

# _Steerer -----------------------------------------------------------------------------------------

(STEER_NOP, STEER_CMD, STEER_REQ, STEER_REFRESH) = range(4)


class _Steerer(Elaboratable):
    """Connects selected request to DFI interface

    cas/ras/we/is_write/is_read are connected only when ``cmd.valid & cmd.ready``.
    Rank bits are decoded and used to drive cs_n in multi-rank systems,
    STEER_REFRESH always enables all ranks.

    Parameters
    ----------
    commands : [CommandRequest or CommandRequestRW, ...]
        Command streams to choose from. Must be of len=4 in the order:
            NOP, CMD, REQ, REFRESH
        NOP is a CommandRequest (no valid/ready) so it is always considered
        invalid.
    dfi : dfi.Interface
        DFI interface connected to PHY

    Attributes
    ----------
    sel : [Signal(2), ...], in
        Signals for selecting which request gets connected to the corresponding
        DFI phase. The signals should take one of the values from STEER_* to
        select given source.
    """
    def __init__(self, commands, dfi):
        self.commands = commands
        self.dfi      = dfi
        ncmd = len(commands)
        nph  = len(dfi.phases)
        self.sel = [Signal(range(ncmd), name=f"steerer_sel{i}") for i in range(nph)]

    def elaborate(self, platform):
        m = Module()
        commands = self.commands
        dfi = self.dfi

        def valid_and(cmd, attr):
            if not hasattr(cmd, "valid"):
                return Const(0)
            else:
                return cmd.valid & cmd.ready & getattr(cmd, attr)

        for i, (phase, sel) in enumerate(zip(dfi.phases, self.sel)):
            nranks   = len(phase.cs_n)
            rankbits = ceil_log2(nranks)
            m.d.comb += phase.reset_n.eq(1)
            m.d.comb += phase.cke.eq(Const(2**nranks - 1, nranks))
            m.d.comb += phase.odt.eq(Const(2**nranks - 1, nranks))
            if rankbits:
                rank_decoder_o = Signal(nranks)
                rank_sel = Array(cmd.ba[-rankbits:] for cmd in commands)[sel]
                m.d.comb += rank_decoder_o.eq(1 << rank_sel)
                if i == 0:  # Select all ranks on refresh.
                    with m.If(sel == STEER_REFRESH):
                        m.d.sync += phase.cs_n.eq(0)
                    with m.Else():
                        m.d.sync += phase.cs_n.eq(~rank_decoder_o)
                else:
                    m.d.sync += phase.cs_n.eq(~rank_decoder_o)
                m.d.sync += phase.bank.eq(Array(cmd.ba[:-rankbits] for cmd in commands)[sel])
            else:
                m.d.sync += phase.cs_n.eq(0)
                m.d.sync += phase.bank.eq(Array(cmd.ba[:] for cmd in commands)[sel])

            m.d.sync += [
                phase.address.eq(Array(cmd.a for cmd in commands)[sel]),
                phase.cas_n.eq(~Array(valid_and(cmd, "cas") for cmd in commands)[sel]),
                phase.ras_n.eq(~Array(valid_and(cmd, "ras") for cmd in commands)[sel]),
                phase.we_n.eq(~Array(valid_and(cmd, "we") for cmd in commands)[sel]),
            ]

            rddata_ens = Array(valid_and(cmd, "is_read") for cmd in commands)
            wrdata_ens = Array(valid_and(cmd, "is_write") for cmd in commands)
            m.d.sync += [
                phase.rddata_en.eq(rddata_ens[sel]),
                phase.wrdata_en.eq(wrdata_ens[sel]),
            ]
        return m

# Multiplexer --------------------------------------------------------------------------------------

class Multiplexer(Elaboratable):
    """Multiplexes requests from BankMachines to DFI

    This module multiplexes requests from BankMachines (and the Refresher) and
    connects them to DFI. Refresh commands are coordinated between the Refresher
    and BankMachines to ensure there are no conflicts. Enforces required timings
    between commands (some timings are enforced by the BankMachines).

    Parameters
    ----------
    settings : ControllerSettings
        Controller settings (with .phy, .geom and .timing settings)
    bank_machines : [BankMachine, ...]
        Bank machines that generate command requests to the Multiplexer
    refresher : Refresher
        Generates REFRESH command requests
    dfi : dfi.Interface
        DFI connected to the PHY
    interface : ControllerInterface
        Data interface connected directly to the Crossbar
    """
    def __init__(self, settings, bank_machines, refresher, dfi, interface):
        assert settings.phy.nphases == len(dfi.phases)
        self.settings      = settings
        self.bank_machines = bank_machines
        self.refresher     = refresher
        self.dfi           = dfi
        self.interface     = interface

        # Command choosers (created here so e.g. Bandwidth can observe choose_req.cmd).
        requests = [bm.cmd for bm in bank_machines]
        self.choose_cmd = _CommandChooser(requests, name="choose_cmd")
        self.choose_req = _CommandChooser(requests, name="choose_req")

    def elaborate(self, platform):
        m = Module()
        settings      = self.settings
        bank_machines = self.bank_machines
        refresher     = self.refresher
        dfi           = self.dfi
        interface     = self.interface

        ras_allowed = Signal(init=1)
        cas_allowed = Signal(init=1)

        # Read/Write Cmd/Dat phases ----------------------------------------------------------------
        # rdphase/wrphase may be plain ints or Signals (e.g. LPDDR4/LPDDR5 PHYs
        # select the command phase dynamically).
        nphases    = settings.phy.nphases
        rdphase    = settings.phy.rdphase
        wrphase    = settings.phy.wrphase
        if isinstance(rdphase, int):
            rdcmdphase = (rdphase - 1) % nphases
        else:
            rdcmdphase = Signal.like(rdphase)
            m.d.comb += rdcmdphase.eq((rdphase - 1) & (nphases - 1))
        if isinstance(wrphase, int):
            wrcmdphase = (wrphase - 1) % nphases
        else:
            wrcmdphase = Signal.like(wrphase)
            m.d.comb += wrcmdphase.eq((wrphase - 1) & (nphases - 1))

        # Command choosing -------------------------------------------------------------------------
        requests = [bm.cmd for bm in bank_machines]
        m.submodules.choose_cmd = choose_cmd = self.choose_cmd
        m.submodules.choose_req = choose_req = self.choose_req
        if settings.phy.nphases == 1:
            # When only 1 phase, use choose_req for all requests.
            choose_cmd = choose_req
            m.d.comb += choose_req.want_cmds.eq(1)
            m.d.comb += choose_req.want_activates.eq(ras_allowed)
        for i, request in enumerate(requests):
            m.d.comb += request.ready.eq(choose_cmd.req_ready[i] | choose_req.req_ready[i])

        # Command steering -------------------------------------------------------------------------
        nop = CommandRequest(settings.geom.addressbits,
                             exact_log2(len(bank_machines)), name="nop")
        # nop must be 1st
        commands = [nop, choose_cmd.cmd, choose_req.cmd, refresher.cmd]
        m.submodules.steerer = steerer = _Steerer(commands, dfi)

        # tRRD timing (Row to Row delay) -----------------------------------------------------------
        m.submodules.trrdcon = trrdcon = tXXDController(settings.timing.tRRD)
        m.d.comb += trrdcon.valid.eq(choose_cmd.accept() & choose_cmd.activate())

        # tFAW timing (Four Activate Window) -------------------------------------------------------
        m.submodules.tfawcon = tfawcon = tFAWController(settings.timing.tFAW)
        m.d.comb += tfawcon.valid.eq(choose_cmd.accept() & choose_cmd.activate())

        # RAS control ------------------------------------------------------------------------------
        m.d.comb += ras_allowed.eq(trrdcon.ready & tfawcon.ready)

        # tCCD timing (Column to Column delay) -----------------------------------------------------
        m.submodules.tccdcon = tccdcon = tXXDController(settings.timing.tCCD)
        m.d.comb += tccdcon.valid.eq(choose_req.accept() & (choose_req.write() | choose_req.read()))

        # CAS control ------------------------------------------------------------------------------
        m.d.comb += cas_allowed.eq(tccdcon.ready)

        # tWTR timing (Write to Read delay) --------------------------------------------------------
        write_latency = math.ceil(settings.phy.cwl / settings.phy.nphases)
        m.submodules.twtrcon = twtrcon = tXXDController(
            settings.timing.tWTR + write_latency +
            # tCCD must be added since tWTR begins after the transfer is complete
            (settings.timing.tCCD if settings.timing.tCCD is not None else 0))
        m.d.comb += twtrcon.valid.eq(choose_req.accept() & choose_req.write())

        # Read/write turnaround --------------------------------------------------------------------
        read_available  = Signal()
        write_available = Signal()
        reads  = [req.valid & req.is_read for req in requests]
        writes = [req.valid & req.is_write for req in requests]
        m.d.comb += [
            read_available.eq(reduce(or_, reads)),
            write_available.eq(reduce(or_, writes)),
        ]

        # Anti Starvation --------------------------------------------------------------------------
        def anti_starvation(timeout, name):
            en       = Signal(name=f"{name}_time_en")
            max_time = Signal(name=f"max_{name}_time")
            if timeout:
                t = timeout - 1
                time = Signal(range(t + 1), name=f"{name}_time")
                m.d.comb += max_time.eq(time == 0)
                with m.If(~en):
                    m.d.sync += time.eq(t)
                with m.Elif(~max_time):
                    m.d.sync += time.eq(time - 1)
            else:
                m.d.comb += max_time.eq(0)
            return en, max_time

        read_time_en,  max_read_time  = anti_starvation(settings.read_time,  "read")
        write_time_en, max_write_time = anti_starvation(settings.write_time, "write")

        # Refresh ----------------------------------------------------------------------------------
        for bm in bank_machines:
            m.d.comb += bm.refresh_req.eq(refresher.cmd.valid)
        go_to_refresh = Signal()
        bm_refresh_gnts = [bm.refresh_gnt for bm in bank_machines]
        m.d.comb += go_to_refresh.eq(reduce(and_, bm_refresh_gnts))

        # Datapath ---------------------------------------------------------------------------------
        all_rddata      = [p.rddata for p in dfi.phases]
        all_wrdata      = [p.wrdata for p in dfi.phases]
        all_wrdata_mask = [p.wrdata_mask for p in dfi.phases]
        m.d.comb += [
            interface.rdata.eq(Cat(*all_rddata)),
            Cat(*all_wrdata).eq(interface.wdata),
            Cat(*all_wrdata_mask).eq(~interface.wdata_we),
        ]

        def steerer_sel(access):
            assert access in ["read", "write"]
            reqphase, cmdphase = {
                "read":  (rdphase, rdcmdphase),
                "write": (wrphase, wrcmdphase),
            }[access]
            if isinstance(reqphase, int):
                # Static phases: fully unrolled at elaboration.
                stmts = []
                for i in range(nphases):
                    s = STEER_NOP
                    if i == reqphase:
                        s = STEER_REQ
                    elif i == cmdphase:
                        s = STEER_CMD
                    stmts.append(steerer.sel[i].eq(s))
                m.d.comb += stmts
            else:
                # Dynamic phases (Signals): decode at runtime. sel defaults to
                # STEER_NOP (0); CMD assignment loses against REQ on conflict
                # (only possible when nphases == 1, where both point to phase 0).
                for i in range(nphases):
                    with m.If(cmdphase == i):
                        m.d.comb += steerer.sel[i].eq(STEER_CMD)
                    with m.If(reqphase == i):
                        m.d.comb += steerer.sel[i].eq(STEER_REQ)

        # Control FSM ------------------------------------------------------------------------------
        rtw_cycles = max(settings.phy.read_latency - 1, 1)
        rtw_count  = Signal(range(max(rtw_cycles, 2)))

        with m.FSM() as fsm:
            with m.State("READ"):
                m.d.comb += read_time_en.eq(1)
                m.d.comb += choose_req.want_reads.eq(1)
                if settings.phy.nphases == 1:
                    m.d.comb += choose_req.cmd.ready.eq(
                        cas_allowed & (~choose_req.activate() | ras_allowed))
                else:
                    m.d.comb += [
                        choose_cmd.want_activates.eq(ras_allowed),
                        choose_cmd.cmd.ready.eq(~choose_cmd.activate() | ras_allowed),
                        choose_req.cmd.ready.eq(cas_allowed),
                    ]
                steerer_sel(access="read")
                with m.If(write_available):
                    # TODO: switch only after several cycles of ~read_available?
                    with m.If(~read_available | max_read_time):
                        m.d.sync += rtw_count.eq(rtw_cycles - 1)
                        m.next = "RTW"
                with m.If(go_to_refresh):
                    m.next = "REFRESH"
            with m.State("WRITE"):
                m.d.comb += write_time_en.eq(1)
                m.d.comb += choose_req.want_writes.eq(1)
                if settings.phy.nphases == 1:
                    m.d.comb += choose_req.cmd.ready.eq(
                        cas_allowed & (~choose_req.activate() | ras_allowed))
                else:
                    m.d.comb += [
                        choose_cmd.want_activates.eq(ras_allowed),
                        choose_cmd.cmd.ready.eq(~choose_cmd.activate() | ras_allowed),
                        choose_req.cmd.ready.eq(cas_allowed),
                    ]
                steerer_sel(access="write")
                with m.If(read_available):
                    with m.If(~write_available | max_write_time):
                        m.next = "WTR"
                with m.If(go_to_refresh):
                    m.next = "REFRESH"
            with m.State("REFRESH"):
                m.d.comb += steerer.sel[0].eq(STEER_REFRESH)
                m.d.comb += refresher.cmd.ready.eq(1)
                with m.If(refresher.cmd.last):
                    m.next = "READ"
            with m.State("WTR"):
                with m.If(twtrcon.ready):
                    m.next = "READ"
            # TODO: reduce this, actual limit is around (cl+1)/nphases
            with m.State("RTW"):
                with m.If(rtw_count == 0):
                    m.next = "WRITE"
                with m.Else():
                    m.d.sync += rtw_count.eq(rtw_count - 1)
        return m
