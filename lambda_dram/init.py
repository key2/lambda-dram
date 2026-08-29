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


def reg(fields):
    """Pack a mode register from ``[(bit_offset, bit_width, value), ...]``."""
    regval  = 0
    written = 0
    for shift, width, val in fields:
        mask = (2**width - 1) << shift
        assert written & mask == 0, f"Would overwrite another field: 0b{mask ^ written:032b}"
        assert val < 2**width, f"Value larger than field width: val={val}, width={width}"
        regval |= (val << shift) & mask
        written |= mask
    return regval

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

# DDR2 ---------------------------------------------------------------------------------------------

def get_ddr2_phy_init_sequence(phy_settings, timing_settings):
    cl   = phy_settings.cl
    bl   = 4
    wr   = 2
    mr   = (bl.bit_length() - 1) + (cl << 4) + (wr << 9)
    emr  = 0
    emr2 = 0
    emr3 = 0
    ocd  = 7 << 7
    reset_dll = 1 << 8

    init_sequence = [
        control("Bring CKE high", CKE, delay_us=20),
        command("Precharge All", 0x0400, 0, PRECHARGE_ALL),
        command("Load Extended Mode Register 3", emr3, 3, MODE_REGISTER),
        command("Load Extended Mode Register 2", emr2, 2, MODE_REGISTER),
        command("Load Extended Mode Register", emr, 1, MODE_REGISTER),
        command(f"Load Mode Register / Reset DLL, CL={cl}, BL={bl}", mr + reset_dll, 0,
                MODE_REGISTER, delay_us=1),
        command("Precharge All", 0x0400, 0, PRECHARGE_ALL),
        command("Auto Refresh", 0x0, 0, AUTO_REFRESH, delay_us=1),
        command("Auto Refresh", 0x0, 0, AUTO_REFRESH, delay_us=1),
        command(f"Load Mode Register / CL={cl}, BL={bl}", mr, 0, MODE_REGISTER, delay_us=1),
        command("Load Extended Mode Register / OCD Default", emr + ocd, 1, MODE_REGISTER),
        command("Load Extended Mode Register / OCD Exit", emr, 1, MODE_REGISTER),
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

# DDR4 ---------------------------------------------------------------------------------------------

def format_mr0_ddr4(bl, cl, wr, dll_reset):
    bl_to_mr0 = {
        4: 0b10,
        8: 0b00,
    }
    cl_to_mr0 = {
         9: 0b00000, 10: 0b00001, 11: 0b00010, 12: 0b00011, 13: 0b00100,
        14: 0b00101, 15: 0b00110, 16: 0b00111, 18: 0b01000, 20: 0b01001,
        22: 0b01010, 24: 0b01011, 23: 0b01100, 17: 0b01101, 19: 0b01110,
        21: 0b01111, 25: 0b10000, 26: 0b10001, 27: 0b10010, 28: 0b10011,
        29: 0b10100, 30: 0b10101, 31: 0b10110, 32: 0b10111,
    }
    wr_to_mr0 = {
        10: 0b0000, 12: 0b0001, 14: 0b0010, 16: 0b0011, 18: 0b0100,
        20: 0b0101, 24: 0b0110, 22: 0b0111, 26: 0b1000, 28: 0b1001,
    }
    mr0 = bl_to_mr0[bl]
    mr0 |= (cl_to_mr0[cl] & 0b1) << 2
    mr0 |= ((cl_to_mr0[cl] >> 1) & 0b111) << 4
    mr0 |= ((cl_to_mr0[cl] >> 4) & 0b1) << 12
    mr0 |= dll_reset << 8
    mr0 |= (wr_to_mr0[wr] & 0b111) << 9
    mr0 |= (wr_to_mr0[wr] >> 3) << 13
    return mr0


def format_mr1_ddr4(dll_enable, ron, rtt_nom, tdqs=0):
    mr1 = dll_enable
    mr1 |= ((ron >> 0) & 0b1) << 1
    mr1 |= ((ron >> 1) & 0b1) << 2
    mr1 |= ((rtt_nom >> 0) & 0b1) << 8
    mr1 |= ((rtt_nom >> 1) & 0b1) << 9
    mr1 |= ((rtt_nom >> 2) & 0b1) << 10
    mr1 |= (tdqs & 0b1) << 11
    return mr1


def format_mr2_ddr4(cwl, rtt_wr):
    cwl_to_mr2 = {9: 0b000, 10: 0b001, 11: 0b010, 12: 0b011,
                  14: 0b100, 16: 0b101, 18: 0b110, 20: 0b111}
    mr2 = cwl_to_mr2[cwl] << 3
    mr2 |= rtt_wr << 9
    return mr2


def format_mr3_ddr4(fine_refresh_mode):
    fine_refresh_mode_to_mr3 = {"1x": 0b000, "2x": 0b001, "4x": 0b010}
    return fine_refresh_mode_to_mr3[fine_refresh_mode] << 6


def format_mr6_ddr4(tccd):
    tccd_to_mr6 = {4: 0b000, 5: 0b001, 6: 0b010, 7: 0b011, 8: 0b100}
    return tccd_to_mr6[tccd] << 10


ddr4_z_to_rtt_nom = {
    "disabled": 0b000, "60ohm": 0b001, "120ohm": 0b010, "40ohm": 0b011,
    "240ohm": 0b100, "48ohm": 0b101, "80ohm": 0b110, "34ohm": 0b111,
}

ddr4_z_to_rtt_wr = {
    "disabled": 0b000, "120ohm": 0b001, "240ohm": 0b010, "high-z": 0b011, "80ohm": 0b100,
}

ddr4_z_to_ron = {
    "34ohm": 0b00,
    "48ohm": 0b01,
}


def get_ddr4_phy_init_sequence(phy_settings, timing_settings):
    cl  = phy_settings.cl
    bl  = 8
    cwl = phy_settings.cwl

    # Get electrical settings (or use default: point to point).
    rtt_nom = getattr(phy_settings, "rtt",    "40ohm")
    rtt_wr  = getattr(phy_settings, "rtt_wr", "120ohm")
    ron     = getattr(phy_settings, "ron",    "34ohm")
    tdqs    = getattr(phy_settings, "tdqs",   0)
    dm      = 1
    assert not (dm and tdqs)

    wr  = max(timing_settings.tWTR*phy_settings.nphases, 10)  # >= ceiling(tWR/tCK)
    mr0 = format_mr0_ddr4(bl, cl, wr, 1)
    mr1 = format_mr1_ddr4(1, ddr4_z_to_ron[ron], ddr4_z_to_rtt_nom[rtt_nom], tdqs)
    mr2 = format_mr2_ddr4(cwl, ddr4_z_to_rtt_wr[rtt_wr])
    mr3 = format_mr3_ddr4(timing_settings.fine_refresh_mode)
    mr4 = 0
    mr5 = dm << 10
    mr6 = format_mr6_ddr4(4)

    init_sequence = [
        control("Release reset", UNRESET, delay_us=50),
        control("Bring CKE high", CKE, delay_us=10),
        command("Load Mode Register 3", mr3, 3, MODE_REGISTER),
        command("Load Mode Register 6", mr6, 6, MODE_REGISTER),
        command("Load Mode Register 5", mr5, 5, MODE_REGISTER),
        command("Load Mode Register 4", mr4, 4, MODE_REGISTER),
        command(f"Load Mode Register 2, CWL={cwl}", mr2, 2, MODE_REGISTER),
        command("Load Mode Register 1", mr1, 1, MODE_REGISTER),
        command(f"Load Mode Register 0, CL={cl}, BL={bl}", mr0, 0, MODE_REGISTER, delay_us=1),
        command("ZQ Calibration", 0x0400, 0, ZQ_CALIBRATION, delay_us=1),
    ]
    return init_sequence, {1: mr1}

# LPDDR4 -------------------------------------------------------------------------------------------

# DFI ZQC (we|cs) with this bank address encodes the LPDDR4 MPC command; the DFI
# address provides the MPC op code (LPDDR4 PHY convention, as in LiteDRAM).
LPDDR4_SPECIAL_CMD_MPC = 0
LPDDR4_MPC_ZQC_START   = 0b1001111
LPDDR4_MPC_ZQC_LATCH   = 0b1010001

# Table 28 (JESD209-4): frequency ranges for RL/WL/nWR/nRTP (no DBI, WL set A).
LPDDR4_FREQUENCY_RANGES = [
    # RL  WL  nWR nRTP  fmin   fmax
    ( 6,   4,  6,  8,     10,  266),
    (10,   6, 10,  8,    266,  533),
    (14,   8, 16,  8,    533,  800),
    (20,  10, 20,  8,    800, 1066),
    (24,  12, 24, 10,   1066, 1333),
    (28,  14, 30, 12,   1333, 1600),
    (32,  16, 34, 14,   1600, 1866),
    (36,  18, 40, 16,   1866, 2133),
]


def get_default_lpddr4_cl_cwl(tck):
    """Default RL/WL (no DBI, WL set A) for a given DRAM clock period."""
    freq_mhz = 1/tck/1e6
    for rl, wl, _, _, fmin, fmax in LPDDR4_FREQUENCY_RANGES:
        if fmin < freq_mhz <= fmax:
            return rl, wl
    raise ValueError(f"LPDDR4 frequency out of range: {freq_mhz} MHz")


def get_lpddr4_phy_init_sequence(phy_settings, timing_settings):
    cl  = phy_settings.cl
    cwl = phy_settings.cwl
    bl  = 16
    dq_odt = getattr(phy_settings, "dq_odt", "RZQ/2")
    ca_odt = getattr(phy_settings, "ca_odt", "RZQ/2")
    pull_down_drive_strength = getattr(phy_settings, "pull_down_drive_strength", "RZQ/2")

    def get_nwr():
        for rl, wl, nwr, nrtp, fmin, fmax in LPDDR4_FREQUENCY_RANGES:
            if rl == cl:
                assert wl == cwl, "Wrong (RL, WL) combination"
                return nwr
        raise ValueError(f"Unknown RL: {cl}")

    nwr = get_nwr()

    odt_map = {
        "disable": 0b000, "RZQ/1": 0b001, "RZQ/2": 0b010, "RZQ/3": 0b011,
        "RZQ/4": 0b100, "RZQ/5": 0b101, "RZQ/6": 0b110,
    }

    mr = {}
    mr[1] = reg([
        (0, 2, {16: 0b00, 32: 0b01, "on-the-fly": 0b10}[bl]),
        (2, 1, 1),  # 2tCK WR preamble
        (3, 1, 0),  # static RD preamble
        (4, 3, {6: 0b000, 10: 0b001, 16: 0b010, 20: 0b011,
                24: 0b100, 30: 0b101, 34: 0b110, 40: 0b111}[nwr]),
        (7, 1, 0),  # 0.5tCK RD postamble
    ])
    mr[2] = reg([
        (0, 3, {6: 0b000, 10: 0b001, 14: 0b010, 20: 0b011,      # RL (DBI-RD disabled)
                24: 0b100, 28: 0b101, 32: 0b110, 36: 0b111}[cl]),
        (3, 3, {4: 0b000, 6: 0b001, 8: 0b010, 10: 0b011,        # WL, set A
                12: 0b100, 14: 0b101, 16: 0b110, 18: 0b111}[cwl]),
        (6, 1, 0),  # use set A
        (7, 1, 0),  # write leveling disabled
    ])
    mr[3] = reg([  # defaults
        (0, 1, 1),
        (3, 3, odt_map[pull_down_drive_strength]),
    ])
    mr[11] = reg([
        (0, 3, odt_map[dq_odt]),
        (4, 3, odt_map[ca_odt]),
    ])
    mr[13] = 0  # defaults (data mask enabled, frequency set point 0)

    def cmd_mr(ma):
        # Mode Register Write as expected by LPDDR4 PHYs over DFI:
        # DFI address = opcode, DFI bank = MR address.
        op = mr[ma]
        assert ma < 2**6, f"MR address too big: {ma}"
        assert op < 2**8, f"MR opcode too big: {op}"
        return command(f"Load Mode Register {ma}", op, ma, MODE_REGISTER, delay_us=1)

    init_sequence = [
        # "Reset Initialization with Stable Power": tINIT1 (200us) is assumed to
        # have elapsed (e.g. bitstream load time); reset for tPW_RESET, then wait
        # tINIT3 (2ms) before CKE, tINIT5 (2us) before the first command.
        control("Assert reset", DFII_CONTROL_ODT, delay_us=1),
        control("Release reset", UNRESET, delay_us=2000),
        control("Bring CKE high", CKE, delay_us=2),
        *[cmd_mr(ma) for ma in sorted(mr.keys())],
        command("ZQ Calibration start", LPDDR4_MPC_ZQC_START, LPDDR4_SPECIAL_CMD_MPC,
                ZQ_CALIBRATION, delay_us=1),
        command("ZQ Calibration latch", LPDDR4_MPC_ZQC_LATCH, LPDDR4_SPECIAL_CMD_MPC,
                ZQ_CALIBRATION, delay_us=1),
    ]
    return init_sequence, mr

# Dispatch -----------------------------------------------------------------------------------------

def get_sdram_phy_init_sequence(phy_settings, timing_settings):
    return {
        "SDR":    get_sdr_phy_init_sequence,
        "DDR2":   get_ddr2_phy_init_sequence,
        "DDR3":   get_ddr3_phy_init_sequence,
        "DDR4":   get_ddr4_phy_init_sequence,
        "LPDDR4": get_lpddr4_phy_init_sequence,
    }[phy_settings.memtype](phy_settings, timing_settings)
