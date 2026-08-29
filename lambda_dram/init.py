#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2013-2014 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2013-2020 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""DRAM initialization sequences (software side, executed through the DFIInjector CSRs).

Unlike LiteDRAM (which renders C code), sequences are returned as structured
:class:`InitStep` entries that a host program, BIOS generator, or simulation
testbench can execute against the DFIInjector CSR interface.
"""

from dataclasses import dataclass
from typing import Optional

# DFII command register bits (must match dfii.PhaseInjector.Command field order).
DFII_COMMAND_CS   = 1 << 0
DFII_COMMAND_WE   = 1 << 1
DFII_COMMAND_CAS  = 1 << 2
DFII_COMMAND_RAS  = 1 << 3
DFII_COMMAND_WRDATA = 1 << 4
DFII_COMMAND_RDDATA = 1 << 5

# DFII control register bits (must match dfii.DFIInjector.Control field order).
DFII_CONTROL_SEL     = 1 << 0
DFII_CONTROL_CKE     = 1 << 1
DFII_CONTROL_ODT     = 1 << 2
DFII_CONTROL_RESET_N = 1 << 3


@dataclass
class InitStep:
    comment: str
    kind:    str            # "control" (write control CSR) or "command" (issue phase command)
    value:   int            # control value, or command register value
    address: int = 0        # DFI address (command steps)
    bank:    int = 0        # DFI bank (command steps)
    delay_us: float = 0     # wait after the step, in microseconds (approximate, min)


def control(comment, value, delay_us=0):
    return InitStep(comment=comment, kind="control", value=value, delay_us=delay_us)


def command(comment, a, ba, value, delay_us=0):
    return InitStep(comment=comment, kind="command", value=value, address=a, bank=ba,
                    delay_us=delay_us)


PRECHARGE_ALL = DFII_COMMAND_RAS | DFII_COMMAND_WE | DFII_COMMAND_CS
MODE_REGISTER = DFII_COMMAND_RAS | DFII_COMMAND_CAS | DFII_COMMAND_WE | DFII_COMMAND_CS
AUTO_REFRESH  = DFII_COMMAND_RAS | DFII_COMMAND_CAS | DFII_COMMAND_CS
ZQ_CALIBRATION = DFII_COMMAND_WE | DFII_COMMAND_CS
UNRESET = DFII_CONTROL_ODT | DFII_CONTROL_RESET_N
CKE     = DFII_CONTROL_CKE | DFII_CONTROL_ODT | DFII_CONTROL_RESET_N

# SDR ----------------------------------------------------------------------------------------------

def get_sdr_phy_init_sequence(phy_settings, timing_settings):
    cl = phy_settings.cl
    bl = phy_settings.nphases
    mr = (bl.bit_length() - 1) + (cl << 4)
    reset_dll = 1 << 8

    init_sequence = [
        control("Bring CKE high", CKE, delay_us=20),
        command("Precharge All", 0x0400, 0, PRECHARGE_ALL),
        command(f"Load Mode Register / Reset DLL, CL={cl}, BL={bl}", mr + reset_dll, 0,
                MODE_REGISTER, delay_us=1),
        command("Precharge All", 0x0400, 0, PRECHARGE_ALL),
        command("Auto Refresh", 0x0, 0, AUTO_REFRESH, delay_us=1),
        command("Auto Refresh", 0x0, 0, AUTO_REFRESH, delay_us=1),
        command(f"Load Mode Register / CL={cl}, BL={bl}", mr, 0, MODE_REGISTER, delay_us=1),
    ]
    return init_sequence, None

# DDR3 ---------------------------------------------------------------------------------------------

def format_mr0_ddr3(bl, cl, wr, dll_reset):
    bl_to_mr0 = {
        4: 0b10,
        8: 0b00,
    }
    cl_to_mr0 = {
         5: 0b0010,
         6: 0b0100,
         7: 0b0110,
         8: 0b1000,
         9: 0b1010,
        10: 0b1100,
        11: 0b1110,
        12: 0b0001,
        13: 0b0011,
        14: 0b0101,
    }
    wr_to_mr0 = {
        16: 0b000,
         5: 0b001,
         6: 0b010,
         7: 0b011,
         8: 0b100,
        10: 0b101,
        12: 0b110,
        14: 0b111,
    }
    mr0 = bl_to_mr0[bl]
    mr0 |= (cl_to_mr0[cl] & 1) << 2
    mr0 |= ((cl_to_mr0[cl] >> 1) & 0b111) << 4
    mr0 |= dll_reset << 8
    mr0 |= wr_to_mr0[wr] << 9
    return mr0


def format_mr1_ddr3(ron, rtt_nom, tdqs=0):
    mr1 = ((ron >> 0) & 1) << 1
    mr1 |= ((ron >> 1) & 1) << 5
    mr1 |= ((rtt_nom >> 0) & 1) << 2
    mr1 |= ((rtt_nom >> 1) & 1) << 6
    mr1 |= ((rtt_nom >> 2) & 1) << 9
    mr1 |= (tdqs & 1) << 11
    return mr1


def format_mr2_ddr3(cwl, rtt_wr):
    mr2 = (cwl - 5) << 3
    mr2 |= rtt_wr << 9
    return mr2


z_to_rtt_nom = {
    "disabled": 0,
    "60ohm":    1,
    "120ohm":   2,
    "40ohm":    3,
    "20ohm":    4,
    "30ohm":    5,
}

z_to_rtt_wr = {
    "disabled": 0,
    "60ohm":    1,
    "120ohm":   2,
}

z_to_ron = {
    "40ohm": 0,
    "34ohm": 1,
}


def get_ddr3_phy_init_sequence(phy_settings, timing_settings):
    cl  = phy_settings.cl
    bl  = 8
    cwl = phy_settings.cwl

    # Get electrical settings (or use default: point to point).
    rtt_nom = getattr(phy_settings, "rtt",     "60ohm")
    rtt_wr  = getattr(phy_settings, "rtt_wr",  "60ohm")
    ron     = getattr(phy_settings, "ron",     "34ohm")
    tdqs    = getattr(phy_settings, "tdqs",    0)

    wr  = max(timing_settings.tWTR*phy_settings.nphases, 5)  # >= ceiling(tWR/tCK)
    mr0 = format_mr0_ddr3(bl, cl, wr, 1)
    mr1 = format_mr1_ddr3(z_to_ron[ron], z_to_rtt_nom[rtt_nom], tdqs)
    mr2 = format_mr2_ddr3(cwl, z_to_rtt_wr[rtt_wr])
    mr3 = 0

    init_sequence = [
        control("Release reset", UNRESET, delay_us=50),
        control("Bring CKE high", CKE, delay_us=10),
        command(f"Load Mode Register 2, CWL={cwl}", mr2, 2, MODE_REGISTER),
        command("Load Mode Register 3", mr3, 3, MODE_REGISTER),
        command("Load Mode Register 1", mr1, 1, MODE_REGISTER),
        command(f"Load Mode Register 0, CL={cl}, BL={bl}", mr0, 0, MODE_REGISTER, delay_us=1),
        command("ZQ Calibration", 0x0400, 0, ZQ_CALIBRATION, delay_us=1),
    ]
    return init_sequence, {1: mr1}

# Dispatch -----------------------------------------------------------------------------------------

def get_sdram_phy_init_sequence(phy_settings, timing_settings):
    return {
        "SDR":  get_sdr_phy_init_sequence,
        "DDR3": get_ddr3_phy_init_sequence,
    }[phy_settings.memtype](phy_settings, timing_settings)
