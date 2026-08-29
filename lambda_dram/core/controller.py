#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM Controller."""

from amaranth.hdl import *
from amaranth.utils import exact_log2

from lambda_dram.common import Settings, ControllerInterface, burst_lengths
from lambda_dram import dfi
from lambda_dram.core.refresher import Refresher
from lambda_dram.core.bankmachine import BankMachine
from lambda_dram.core.multiplexer import Multiplexer

# Settings -----------------------------------------------------------------------------------------

class ControllerSettings(Settings):
    def __init__(self,
        # Command buffers.
        cmd_buffer_depth    = 8,
        cmd_buffer_buffered = False,

        # Read/Write times.
        read_time           = 32,
        write_time          = 16,

        # Bandwidth.
        with_bandwidth      = False,
        bandwidth_period_bits = 24,

        # Refresh.
        with_refresh        = True,
        refresh_cls         = Refresher,
        refresh_zqcs_freq   = 1e0,
        refresh_postponing  = 1,

        # Auto-Precharge.
        with_auto_precharge = True,

        # Address mapping.
        address_mapping     = "ROW_BANK_COL",

        # Bank byte alignment.
        bank_byte_alignment = 0):
        self.set_attributes(locals())

# Controller ---------------------------------------------------------------------------------------

class DRAMController(Elaboratable):
    """DRAM Controller (LiteDRAMController equivalent).

    Attributes
    ----------
    interface : ControllerInterface
        Per-bank command interface + data path, connected to the Crossbar.
    dfi : dfi.Interface
        DFI interface, connected to the PHY (optionally through a DFIInjector).
    """
    def __init__(self, phy_settings, geom_settings, timing_settings, clk_freq,
                 controller_settings=None):
        if controller_settings is None:
            controller_settings = ControllerSettings()
        if phy_settings.memtype == "SDR":
            burst_length = phy_settings.nphases
        else:
            burst_length = burst_lengths[phy_settings.memtype]
        address_align = exact_log2(burst_length)

        # Settings ---------------------------------------------------------------------------------
        self.settings        = controller_settings
        self.settings.phy    = phy_settings
        self.settings.geom   = geom_settings
        self.settings.timing = timing_settings
        self.clk_freq        = clk_freq

        nranks = phy_settings.nranks
        nbanks = 2**geom_settings.bankbits

        # Interface to the Crossbar (user side) ----------------------------------------------------
        self.interface = ControllerInterface(address_align, self.settings)

        # DFI Interface (memory side) --------------------------------------------------------------
        self.dfi = dfi.Interface(
            addressbits = geom_settings.addressbits,
            bankbits    = geom_settings.bankbits,
            nranks      = phy_settings.nranks,
            databits    = phy_settings.dfi_databits,
            nphases     = phy_settings.nphases)

        # Submodules (constructed here so the Crossbar/user can reference them pre-elaboration) ----
        self.refresher = self.settings.refresh_cls(self.settings,
            clk_freq   = clk_freq,
            zqcs_freq  = self.settings.refresh_zqcs_freq,
            postponing = self.settings.refresh_postponing)

        self.bank_machines = []
        for n in range(nranks*nbanks):
            bank_machine = BankMachine(n,
                address_width = self.interface.address_width,
                address_align = address_align,
                nranks        = nranks,
                settings      = self.settings)
            self.bank_machines.append(bank_machine)

        self.multiplexer = Multiplexer(
            settings      = self.settings,
            bank_machines = self.bank_machines,
            refresher     = self.refresher,
            dfi           = self.dfi,
            interface     = self.interface)

        # Bandwidth monitor (optional; CSR bus exposed as self.bandwidth.bus) -----------------------
        self.bandwidth = None
        if self.settings.with_bandwidth:
            from lambda_dram.core.bandwidth import Bandwidth
            self.bandwidth = Bandwidth(self.multiplexer.choose_req.cmd,
                                       data_width  = self.interface.data_width,
                                       period_bits = self.settings.bandwidth_period_bits)

    def elaborate(self, platform):
        m = Module()
        m.submodules.refresher = self.refresher
        for n, bank_machine in enumerate(self.bank_machines):
            m.submodules[f"bankmachine{n}"] = bank_machine
            m.d.comb += self.interface.banks[n].connect(bank_machine.req)
        m.submodules.multiplexer = self.multiplexer
        if self.bandwidth is not None:
            m.submodules.bandwidth = self.bandwidth
        return m
