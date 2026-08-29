#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2018 John Sully <john@csquare.ca>
# SPDX-License-Identifier: BSD-2-Clause

"""Crossbar: multiplexes the DRAMController (slave) between NativePorts (masters)."""

from amaranth.hdl import *
from amaranth.utils import ceil_log2, exact_log2

from lambda_dram.common import NativePort
from lambda_dram.core.multiplexer import RoundRobin


class Crossbar(Elaboratable):
    """Multiplexes the DRAMController (slave) between ports (masters)

    To get a port to the DRAM, use the ``get_port`` method (before elaboration).

    The crossbar routes requests from masters to the BankMachines and connects
    the data path directly to the Multiplexer. It performs address translation
    based on the chosen ``controller.settings.address_mapping``.
    Internally, all masters are multiplexed between controller banks based on
    the bank address (extracted from the presented address). Each bank has
    a RoundRobin arbiter that selects from masters that want to access this
    bank and are not already locked.

    Locks (BankPort.lock) make sure that, when a master starts a transaction
    with a given bank (which may include multiple reads/writes), no other bank
    will be assigned to it during this time.
    The arbiter (of a bank) considers a given master as a candidate for
    selection if:
     - the master's command is valid
     - the master addresses the arbiter's bank
     - the master is not locked
       * i.e. it is not in a transaction with another bank
       * i.e. no other bank's arbiter granted permission for this master (with
         bank.lock being active)

    Data ready/valid signals for banks are routed from bankmachines with
    a latency that synchronizes them with the data coming over the datapath.

    Parameters
    ----------
    controller : ControllerInterface
        Interface to the DRAMController.

    Attributes
    ----------
    masters : [NativePort, ...]
        DRAM memory ports.
    """
    def __init__(self, controller):
        self.controller = controller

        self.rca_bits         = controller.address_width
        self.nbanks           = controller.nbanks
        self.nranks           = controller.nranks
        self.cmd_buffer_depth = controller.settings.cmd_buffer_depth
        self.read_latency     = controller.settings.phy.read_latency + 1
        self.write_latency    = controller.settings.phy.write_latency + 1

        self.bank_bits = exact_log2(self.nbanks)
        self.rank_bits = exact_log2(self.nranks)

        self.masters   = []
        self._adapters = []
        self._elaborated = False

    def get_port(self, mode="both", data_width=None, clock_domain="sync", reverse=False):
        if self._elaborated:
            raise RuntimeError("Cannot add ports after elaboration")

        from lambda_dram.frontend.adapter import NativePortCDC, NativePortConverter

        if data_width is None:
            # Use internal data width when no width adaptation is requested.
            data_width = self.controller.data_width

        # Crossbar port ----------------------------------------------------------------------------
        port = NativePort(
            mode          = mode,
            address_width = self.rca_bits + self.bank_bits - self.rank_bits,
            data_width    = self.controller.data_width,
            clock_domain  = "sync",
            id            = len(self.masters))
        self.masters.append(port)

        # Clock domain crossing --------------------------------------------------------------------
        if clock_domain != "sync":
            new_port = NativePort(
                mode          = mode,
                address_width = port.address_width,
                data_width    = port.data_width,
                clock_domain  = clock_domain,
                id            = port.id)
            self._adapters.append(NativePortCDC(new_port, port))
            port = new_port

        # Data width conversion --------------------------------------------------------------------
        if data_width != self.controller.data_width:
            if data_width > self.controller.data_width:
                addr_shift = -exact_log2(data_width//self.controller.data_width)
            else:
                addr_shift = exact_log2(self.controller.data_width//data_width)
            new_port = NativePort(
                mode          = mode,
                address_width = port.address_width + addr_shift,
                data_width    = data_width,
                clock_domain  = clock_domain,
                id            = port.id)
            converter = NativePortConverter(new_port, port, reverse)
            if clock_domain != "sync":
                converter = DomainRenamer(clock_domain)(converter)
            self._adapters.append(converter)
            port = new_port

        return port

    def elaborate(self, platform):
        self._elaborated = True
        m = Module()
        controller = self.controller
        nmasters   = len(self.masters)

        for n, adapter in enumerate(self._adapters):
            m.submodules[f"adapter{n}"] = adapter

        # Address mapping --------------------------------------------------------------------------
        cba_shifts = {
            "ROW_BANK_COL": max(
                controller.settings.geom.colbits - controller.address_align,
                0 if getattr(controller.settings, "bank_byte_alignment", 0) == 0 else
                exact_log2(controller.settings.bank_byte_alignment
                           // (controller.data_width // 8)),
            )
        }
        cba_shift = cba_shifts[controller.settings.address_mapping]
        m_ba  = [m_.get_bank_address(self.bank_bits, cba_shift) for m_ in self.masters]
        m_rca = [m_.get_row_column_address(self.bank_bits, self.rca_bits, cba_shift)
                 for m_ in self.masters]

        master_readys       = [Const(0)]*nmasters
        master_wdata_readys = [Const(0)]*nmasters
        master_rdata_valids = [Const(0)]*nmasters

        arbiters = [RoundRobin(nmasters) for n in range(self.nbanks)]
        for nb, arbiter in enumerate(arbiters):
            m.submodules[f"arbiter{nb}"] = arbiter
            bank = controller.banks[nb]

            # For each master, determine if another bank locks it ----------------------------------
            master_locked = []
            for nm, master in enumerate(self.masters):
                locked = Const(0)
                for other_nb, other_arbiter in enumerate(arbiters):
                    if other_nb != nb:
                        other_bank = controller.banks[other_nb]
                        locked = locked | (other_bank.lock & (other_arbiter.grant == nm))
                master_locked.append(locked)

            # Arbitrate ----------------------------------------------------------------------------
            bank_selected  = [(ba == nb) & ~locked for ba, locked in zip(m_ba, master_locked)]
            bank_requested = [bs & master.cmd.valid for bs, master in zip(bank_selected, self.masters)]
            m.d.comb += [
                arbiter.request.eq(Cat(*bank_requested)),
                arbiter.ce.eq(~bank.valid & ~bank.lock),
            ]

            # Route requests -----------------------------------------------------------------------
            m.d.comb += [
                bank.addr.eq(Array(m_rca)[arbiter.grant]),
                bank.we.eq(Array(m_.cmd.p.we for m_ in self.masters)[arbiter.grant]),
                bank.valid.eq(Array(bank_requested)[arbiter.grant]),
            ]
            master_readys = [master_ready | ((arbiter.grant == nm) & bank_selected[nm] & bank.ready)
                for nm, master_ready in enumerate(master_readys)]
            master_wdata_readys = [master_wdata_ready | ((arbiter.grant == nm) & bank.wdata_ready)
                for nm, master_wdata_ready in enumerate(master_wdata_readys)]
            master_rdata_valids = [master_rdata_valid | ((arbiter.grant == nm) & bank.rdata_valid)
                for nm, master_rdata_valid in enumerate(master_rdata_valids)]

        # Delay write/read signals based on their latency ------------------------------------------
        for nm, master_wdata_ready in enumerate(master_wdata_readys):
            for i in range(self.write_latency):
                new_master_wdata_ready = Signal(name=f"master{nm}_wdata_ready_d{i+1}")
                m.d.sync += new_master_wdata_ready.eq(master_wdata_ready)
                master_wdata_ready = new_master_wdata_ready
            master_wdata_readys[nm] = master_wdata_ready

        for nm, master_rdata_valid in enumerate(master_rdata_valids):
            for i in range(self.read_latency):
                new_master_rdata_valid = Signal(name=f"master{nm}_rdata_valid_d{i+1}")
                m.d.sync += new_master_rdata_valid.eq(master_rdata_valid)
                master_rdata_valid = new_master_rdata_valid
            master_rdata_valids[nm] = master_rdata_valid

        for master, master_ready in zip(self.masters, master_readys):
            m.d.comb += master.cmd.ready.eq(master_ready)
        for master, master_wdata_ready in zip(self.masters, master_wdata_readys):
            m.d.comb += master.wdata.ready.eq(master_wdata_ready)
        for master, master_rdata_valid in zip(self.masters, master_rdata_valids):
            m.d.comb += master.rdata.valid.eq(master_rdata_valid)

        # Route data writes ------------------------------------------------------------------------
        with m.Switch(Cat(*master_wdata_readys)):
            for nm, master in enumerate(self.masters):
                with m.Case(2**nm):
                    m.d.comb += [
                        controller.wdata.eq(master.wdata.p.data),
                        controller.wdata_we.eq(master.wdata.p.we),
                    ]
            with m.Default():
                m.d.comb += [
                    controller.wdata.eq(0),
                    controller.wdata_we.eq(0),
                ]

        # Route data reads -------------------------------------------------------------------------
        for master in self.masters:
            m.d.comb += master.rdata.p.data.eq(controller.rdata)
        return m
