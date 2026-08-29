#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2021 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

"""DFI (DDR PHY Interface) in Amaranth."""

from amaranth.hdl import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out


__all__ = ["phase_signature", "Interface", "connect", "connect_phase"]


def phase_signature(addressbits, bankbits, nranks, databits):
    """Signature of a single DFI phase, from the MC (master) point of view."""
    return wiring.Signature({
        # Command
        "address":      Out(addressbits),
        "bank":         Out(bankbits),
        "cas_n":        Out(1, init=1),
        "cs_n":         Out(nranks, init=2**nranks - 1),
        "ras_n":        Out(1, init=1),
        "we_n":         Out(1, init=1),
        "cke":          Out(nranks),
        "odt":          Out(nranks),
        "reset_n":      Out(1),
        "act_n":        Out(1, init=1),
        # Write data
        "wrdata":       Out(databits),
        "wrdata_en":    Out(1),
        "wrdata_mask":  Out(databits//8),
        # Read data
        "rddata_en":    Out(1),
        "rddata":       In(databits),
        "rddata_valid": In(1),
    })


def interface_signature(addressbits, bankbits, nranks, databits, nphases=1):
    return wiring.Signature({
        f"p{i}": Out(phase_signature(addressbits, bankbits, nranks, databits))
        for i in range(nphases)
    })


class Interface(wiring.PureInterface):
    """DFI interface with ``nphases`` phases.

    ``self.phases`` gives convenient access to the per-phase interfaces.
    """
    def __init__(self, addressbits, bankbits, nranks, databits, nphases=1, *, path=("dfi",)):
        self.addressbits = addressbits
        self.bankbits    = bankbits
        self.nranks      = nranks
        self.databits    = databits
        self.nphases     = nphases
        super().__init__(interface_signature(addressbits, bankbits, nranks, databits, nphases),
                         path=path)
        self.phases = [getattr(self, f"p{i}") for i in range(nphases)]

    def get_standard_names(self, m2s=True, s2m=True):
        """Returns pairs (DFI-mandated signal name, Amaranth signal object)."""
        r = []
        add_suffix = len(self.phases) > 1
        for n, phase in enumerate(self.phases):
            for field, member in phase.signature.members.items():
                is_m2s = member.flow == Out
                if (m2s and is_m2s) or (s2m and not is_m2s):
                    if add_suffix:
                        suffix = ("_p" if is_m2s else "_w") + str(n)
                    else:
                        suffix = ""
                    r.append(("dfi_" + field + suffix, getattr(phase, field)))
        return r


def connect_phase(m, master, slave):
    """Connect a master phase to a slave phase with plain assignments."""
    for field, member in master.signature.members.items():
        if member.flow == Out:
            m.d.comb += getattr(slave, field).eq(getattr(master, field))
        else:
            m.d.comb += getattr(master, field).eq(getattr(slave, field))


def connect(m, master, slave):
    """Connect a master DFI interface to a slave DFI interface."""
    assert len(master.phases) == len(slave.phases)
    for pm, ps in zip(master.phases, slave.phases):
        connect_phase(m, pm, ps)
