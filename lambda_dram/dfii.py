#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""DFI Injector: software (CSR) control of the DFI bus, used for DRAM initialization."""

from amaranth.hdl import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out, connect, flipped

from amaranth_soc import csr

from lambda_dram import dfi

# PhaseInjector ------------------------------------------------------------------------------------

class PhaseInjector(wiring.Component):
    """Software control of a single DFI phase through CSRs."""

    class Command(csr.Register, access="rw"):
        def __init__(self):
            super().__init__({
                "cs":   csr.Field(csr.action.RW, 1),
                "we":   csr.Field(csr.action.RW, 1),
                "cas":  csr.Field(csr.action.RW, 1),
                "ras":  csr.Field(csr.action.RW, 1),
                "wren": csr.Field(csr.action.RW, 1),
                "rden": csr.Field(csr.action.RW, 1),
            })

    class CommandIssue(csr.Register, access="w"):
        def __init__(self):
            super().__init__({"issue": csr.Field(csr.action.W, 1)})

    class Address(csr.Register, access="rw"):
        def __init__(self, width):
            super().__init__({"a": csr.Field(csr.action.RW, width)})

    class BAddress(csr.Register, access="rw"):
        def __init__(self, width):
            super().__init__({"ba": csr.Field(csr.action.RW, width)})

    class WrData(csr.Register, access="rw"):
        def __init__(self, width):
            super().__init__({"data": csr.Field(csr.action.RW, width)})

    class RdData(csr.Register, access="r"):
        def __init__(self, width):
            super().__init__({"data": csr.Field(csr.action.R, width)})

    def __init__(self, phase_params, name, regs):
        """``regs`` is the csr.Builder used by the DFIInjector."""
        self.phase_params = phase_params
        with regs.Cluster(name):
            self._command       = regs.add("command",       self.Command())
            self._command_issue = regs.add("command_issue", self.CommandIssue())
            self._address       = regs.add("address",       self.Address(phase_params["addressbits"]))
            self._baddress      = regs.add("baddress",      self.BAddress(phase_params["bankbits"]))
            self._wrdata        = regs.add("wrdata",        self.WrData(phase_params["databits"]))
            self._rddata        = regs.add("rddata",        self.RdData(phase_params["databits"]))

        super().__init__({
            "phase": Out(dfi.phase_signature(**phase_params)),
        })

    def elaborate(self, platform):
        m = Module()
        phase  = self.phase
        nranks = self.phase_params["nranks"]

        issue = self._command_issue.f.issue.w_stb
        fields = self._command.f

        with m.If(issue):
            m.d.comb += [
                phase.cs_n.eq(Cat(~fields.cs.data for _ in range(nranks))),
                phase.we_n.eq(~fields.we.data),
                phase.cas_n.eq(~fields.cas.data),
                phase.ras_n.eq(~fields.ras.data),
            ]
        with m.Else():
            m.d.comb += [
                phase.cs_n.eq(2**nranks - 1),
                phase.we_n.eq(1),
                phase.cas_n.eq(1),
                phase.ras_n.eq(1),
            ]
        m.d.comb += [
            phase.address.eq(self._address.f.a.data),
            phase.bank.eq(self._baddress.f.ba.data),
            phase.wrdata_en.eq(issue & fields.wren.data),
            phase.rddata_en.eq(issue & fields.rden.data),
            phase.wrdata.eq(self._wrdata.f.data.data),
            phase.wrdata_mask.eq(0),
        ]
        with m.If(phase.rddata_valid):
            m.d.sync += self._rddata.f.data.r_data.eq(phase.rddata)
        return m

# DFIInjector --------------------------------------------------------------------------------------

class DFIInjector(wiring.Component):
    """Multiplexes the DFI master between hardware (controller) and software (CSR) control.

    Attributes
    ----------
    slave : dfi.Interface
        Connected to the DRAM controller.
    master : dfi.Interface
        Connected to the PHY.
    bus : csr.Interface
        CSR bus for software control.
    """

    class Control(csr.Register, access="rw"):
        def __init__(self, sel_init=1):
            super().__init__({
                "sel":     csr.Field(csr.action.RW, 1, init=sel_init),  # 1: hardware control
                "cke":     csr.Field(csr.action.RW, 1),
                "odt":     csr.Field(csr.action.RW, 1),
                "reset_n": csr.Field(csr.action.RW, 1),
            })

    def __init__(self, addressbits, bankbits, nranks, databits, nphases=1,
                 addr_width=10, data_width=32, sel_init=1):
        self.params = dict(addressbits=addressbits, bankbits=bankbits, nranks=nranks,
                           databits=databits)
        self.nphases = nphases
        self.nranks  = nranks

        self.slave  = dfi.Interface(addressbits, bankbits, nranks, databits, nphases,
                                    path=("dfii_slave",))
        # External DFI (optional third source, e.g. for training logic).
        self.ext_dfi     = dfi.Interface(addressbits, bankbits, nranks, databits, nphases,
                                         path=("dfii_ext",))
        self.ext_dfi_sel = Signal()

        regs = csr.Builder(addr_width=addr_width, data_width=data_width)
        self._control = regs.add("control", self.Control(sel_init))
        self._phase_injectors = []
        for n in range(nphases):
            self._phase_injectors.append(PhaseInjector(self.params, f"pi{n}", regs))
        self._bridge = csr.Bridge(regs.as_memory_map())

        super().__init__({
            "master": Out(dfi.interface_signature(addressbits, bankbits, nranks, databits, nphases)),
            "bus":    In(csr.Signature(addr_width=addr_width, data_width=data_width)),
        })
        self.bus.memory_map = self._bridge.bus.memory_map
        self.master.phases = [getattr(self.master, f"p{i}") for i in range(nphases)]

    def elaborate(self, platform):
        m = Module()
        m.submodules.bridge = self._bridge
        connect(m, flipped(self.bus), self._bridge.bus)

        for n, pi in enumerate(self._phase_injectors):
            m.submodules[f"pi{n}"] = pi

        sel = self._control.f.sel.data

        master_phases = [getattr(self.master, f"p{i}") for i in range(self.nphases)]
        slave_phases  = self.slave.phases
        ext_phases    = self.ext_dfi.phases
        csr_phases    = [pi.phase for pi in self._phase_injectors]

        m2s = [name for name, member in master_phases[0].signature.members.items()
               if member.flow == Out]
        s2m = [name for name, member in master_phases[0].signature.members.items()
               if member.flow == In]

        for mp, sp, ep, cp in zip(master_phases, slave_phases, ext_phases, csr_phases):
            for name in m2s:
                # Hardware control (sel=1): controller DFI (or external DFI when ext_dfi_sel).
                # Software control (sel=0): CSR-driven phase.
                hw = Mux(self.ext_dfi_sel, getattr(ep, name), getattr(sp, name))
                m.d.comb += getattr(mp, name).eq(Mux(sel, hw, getattr(cp, name)))
            for name in s2m:
                m.d.comb += [
                    getattr(sp, name).eq(getattr(mp, name)),
                    getattr(ep, name).eq(getattr(mp, name)),
                    getattr(cp, name).eq(getattr(mp, name)),
                ]

        # Global control signals driven from the control register in software mode.
        for cp in csr_phases:
            m.d.comb += [
                cp.cke.eq(Cat(self._control.f.cke.data for _ in range(self.nranks))),
                cp.odt.eq(Cat(self._control.f.odt.data for _ in range(self.nranks))),
                cp.reset_n.eq(self._control.f.reset_n.data),
            ]
        return m
