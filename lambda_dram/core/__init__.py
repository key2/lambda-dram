#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

from amaranth.hdl import *

from lambda_dram import dfi
from lambda_dram.core.controller import ControllerSettings, DRAMController
from lambda_dram.core.crossbar import Crossbar

__all__ = ["ControllerSettings", "DRAMController", "Crossbar", "DRAMCore"]


class DRAMCore(Elaboratable):
    """DRAM controller core: Controller + Crossbar (+ optional DFIInjector).

    Connects to a PHY (anything exposing ``.dfi`` and ``.settings``); user ports are
    obtained with ``crossbar.get_port()`` before elaboration.

    Parameters
    ----------
    phy : PHY
        PHY with ``dfi`` (dfi.Interface) and ``settings`` (PhySettings) attributes.
    module : SDRAMModule
        DRAM module (geometry and timing settings).
    clk_freq : float
        System clock frequency.
    with_dfii : bool
        Insert a DFIInjector between the controller and the PHY; its CSR bus is
        then available as ``self.bus`` (for software-controlled initialization).
    """
    def __init__(self, phy, module, clk_freq, with_dfii=False, dfii_sel_init=1, **kwargs):
        self.phy        = phy
        self.module     = module
        self.clk_freq   = clk_freq
        self.controller = DRAMController(
            phy_settings    = phy.settings,
            geom_settings   = module.geom_settings,
            timing_settings = module.timing_settings,
            clk_freq        = clk_freq,
            **kwargs)
        self.crossbar = Crossbar(self.controller.interface)

        self.dfii = None
        if with_dfii:
            from lambda_dram.dfii import DFIInjector
            self.dfii = DFIInjector(
                addressbits = module.geom_settings.addressbits,
                bankbits    = module.geom_settings.bankbits,
                nranks      = phy.settings.nranks,
                databits    = phy.settings.dfi_databits,
                nphases     = phy.settings.nphases,
                sel_init    = dfii_sel_init)
            self.bus = self.dfii.bus

    def elaborate(self, platform):
        m = Module()
        m.submodules.controller = self.controller
        m.submodules.crossbar   = self.crossbar
        if self.dfii is not None:
            m.submodules.dfii = self.dfii
            dfi.connect(m, self.controller.dfi, self.dfii.slave)
            dfi.connect(m, self.dfii.master, self.phy.dfi)
        else:
            dfi.connect(m, self.controller.dfi, self.phy.dfi)
        return m
