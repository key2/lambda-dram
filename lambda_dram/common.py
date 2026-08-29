#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2016-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2018 John Sully <john@csquare.ca>
# Copyright (c) 2018 bunnie <bunnie@kosagi.com>
# Copyright (c) 2020-2021 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

import math
from collections import OrderedDict
from typing import Optional, Union

from amaranth.hdl import *
from amaranth.lib import data, stream
from amaranth.utils import ceil_log2, exact_log2

# Helpers ------------------------------------------------------------------------------------------

burst_lengths = {
    "SDR":    1,
    "DDR":    4,
    "LPDDR":  4,
    "DDR2":   4,
    "DDR3":   8,
    "DDR4":   8,
    "LPDDR4": 16,
}


def get_default_cl_cwl(memtype, tck):
    f_to_cl_cwl = OrderedDict()
    if memtype == "SDR":
        f_to_cl_cwl[100e6] = (2, None)
        f_to_cl_cwl[133e6] = (3, None)
    elif memtype == "DDR2":
        f_to_cl_cwl[400e6]  = (3, 2)
        f_to_cl_cwl[533e6]  = (4, 3)
        f_to_cl_cwl[677e6]  = (5, 4)
        f_to_cl_cwl[800e6]  = (6, 5)
        f_to_cl_cwl[1066e6] = (7, 5)
    elif memtype == "DDR3":
        f_to_cl_cwl[800e6]  = ( 6, 5)
        f_to_cl_cwl[1066e6] = ( 7, 6)
        f_to_cl_cwl[1333e6] = (10, 7)
        f_to_cl_cwl[1600e6] = (11, 8)
        f_to_cl_cwl[1866e6] = (13, 9)
    elif memtype == "DDR4":
        f_to_cl_cwl[1333e6] = (9,   9)
        f_to_cl_cwl[1600e6] = (11,  9)
        f_to_cl_cwl[1866e6] = (13, 10)
        f_to_cl_cwl[2133e6] = (15, 11)
        f_to_cl_cwl[2400e6] = (16, 12)
        f_to_cl_cwl[2666e6] = (18, 14)
    else:
        raise ValueError(memtype)
    for f, (cl, cwl) in f_to_cl_cwl.items():
        m = 2 if "DDR" in memtype else 1
        if tck >= m/f:
            return cl, cwl
    raise ValueError("tck={} too low for memtype={}".format(tck, memtype))


def get_default_cl(memtype, tck):
    cl, _ = get_default_cl_cwl(memtype, tck)
    return cl


def get_default_cwl(memtype, tck):
    _, cwl = get_default_cl_cwl(memtype, tck)
    return cwl


def get_sys_latency(nphases, cas_latency):
    return math.ceil(cas_latency/nphases)


def get_sys_phase(nphases, sys_latency, cas_latency):
    return sys_latency*nphases - cas_latency

# Settings -----------------------------------------------------------------------------------------

class Settings:
    def set_attributes(self, attributes):
        for k, v in attributes.items():
            if k in ("self", "__class__"):
                continue
            setattr(self, k, v)


class PhySettings(Settings):
    def __init__(self,
            phytype: str,
            memtype: str,        # SDR, DDR, DDR2, ...
            databits: int,       # number of DQ lines
            dfi_databits: int,   # per-phase DFI data width
            nphases: int,        # number of DFI phases
            rdphase: int,        # phase on which READ command will be issued by MC
            wrphase: int,        # phase on which WRITE command will be issued by MC
            cl: int,             # latency (DRAM clk) from READ command to first data
            read_latency: int,   # latency (MC clk) from DFI.rddata_en to DFI.rddata_valid
            write_latency: int,  # latency (MC clk) from DFI.wrdata_en to DFI.wrdata
            strobes: Optional[int] = None,   # number of DQS lines
            nranks: int = 1,                 # number of DRAM ranks
            cwl: Optional[int] = None,       # latency (DRAM clk) from WRITE command to first data
            cmd_latency: Optional[int] = None,  # additional command latency (MC clk)
            cmd_delay: Optional[int] = None,    # used to force cmd delay during initialization
            bitslips: int = 0,   # number of write/read bitslip taps
            delays: int = 0,     # number of write/read delay taps
            # PHY training capabilities
            write_leveling: bool = False,
            write_dq_dqs_training: bool = False,
            write_latency_calibration: bool = False,
            read_leveling: bool = False,
            with_dm: bool = True,
        ):
        if strobes is None:
            strobes = databits // 8
        self.set_attributes(locals())
        self.cwl = cl if cwl is None else cwl
        self.is_rdimm = False

    # Optional DDR3/DDR4 electrical settings:
    def add_electrical_settings(self, rtt_nom=None, rtt_wr=None, ron=None, tdqs=None):
        assert self.memtype in ["DDR3", "DDR4"]
        if rtt_nom is not None:
            self.rtt = rtt_nom
        if rtt_wr is not None:
            self.rtt_wr = rtt_wr
        if ron is not None:
            self.ron = ron
        if tdqs is not None:
            self.tdqs = tdqs


class GeomSettings(Settings):
    def __init__(self, bankbits, rowbits, colbits):
        self.set_attributes(locals())
        self.addressbits = max(rowbits, colbits)


class TimingSettings(Settings):
    def __init__(self, tRP, tRCD, tWR, tWTR, tREFI, tRFC, tFAW, tCCD, tRRD, tRC, tRAS, tZQCS):
        self.set_attributes(locals())

# Internal command/request interfaces --------------------------------------------------------------
#
# These are plain signal bundles (the Amaranth equivalent of the Migen Records used inside
# LiteDRAM). They are internal to the controller so we do not use wiring signatures for them;
# each signal has a single driver.

class BankPort:
    """Crossbar <-> BankMachine request interface (LiteDRAM ``cmd_layout``)."""
    def __init__(self, address_width, name="bank"):
        self.address_width = address_width
        self.valid       = Signal(name=f"{name}__valid")        # M -> S
        self.ready       = Signal(name=f"{name}__ready")        # S -> M
        self.we          = Signal(name=f"{name}__we")           # M -> S
        self.addr        = Signal(address_width, name=f"{name}__addr")  # M -> S
        self.lock        = Signal(name=f"{name}__lock")         # S -> M (internal)
        self.wdata_ready = Signal(name=f"{name}__wdata_ready")  # S -> M
        self.rdata_valid = Signal(name=f"{name}__rdata_valid")  # S -> M

    def connect(self, other):
        """Connect master (self) to slave (other). Returns list of statements."""
        return [
            other.valid.eq(self.valid),
            self.ready.eq(other.ready),
            other.we.eq(self.we),
            other.addr.eq(self.addr),
            self.lock.eq(other.lock),
            self.wdata_ready.eq(other.wdata_ready),
            self.rdata_valid.eq(other.rdata_valid),
        ]


class CommandRequest:
    """Command request (LiteDRAM ``cmd_request_layout``), used as steerer NOP placeholder."""
    def __init__(self, a, ba, name="cmd"):
        self.a   = Signal(a, name=f"{name}__a")
        self.ba  = Signal(ba, name=f"{name}__ba")
        self.cas = Signal(name=f"{name}__cas")
        self.ras = Signal(name=f"{name}__ras")
        self.we  = Signal(name=f"{name}__we")


class CommandRequestRW(CommandRequest):
    """Command request stream (LiteDRAM ``cmd_request_rw_layout`` Endpoint).

    Flows from BankMachines/Refresher to the Multiplexer.
    """
    def __init__(self, a, ba, name="cmd"):
        super().__init__(a, ba, name=name)
        self.valid    = Signal(name=f"{name}__valid")
        self.ready    = Signal(name=f"{name}__ready")
        self.first    = Signal(name=f"{name}__first")
        self.last     = Signal(name=f"{name}__last")
        self.is_cmd   = Signal(name=f"{name}__is_cmd")
        self.is_read  = Signal(name=f"{name}__is_read")
        self.is_write = Signal(name=f"{name}__is_write")

# Controller interface (Crossbar <-> Controller) ---------------------------------------------------

class ControllerInterface:
    """LiteDRAMInterface equivalent: per-bank command ports + shared data path."""
    def __init__(self, address_align, settings):
        rankbits = exact_log2(settings.phy.nranks)
        self.address_align = address_align
        self.address_width = settings.geom.rowbits + settings.geom.colbits + rankbits - address_align
        self.data_width    = settings.phy.dfi_databits*settings.phy.nphases
        self.nbanks        = settings.phy.nranks*(2**settings.geom.bankbits)
        self.nranks        = settings.phy.nranks
        self.settings      = settings

        self.banks    = [BankPort(self.address_width, name=f"bank{i}") for i in range(self.nbanks)]
        self.wdata    = Signal(self.data_width)
        self.wdata_we = Signal(self.data_width//8)
        self.rdata    = Signal(self.data_width)

# Native port ---------------------------------------------------------------------------------------

def cmd_layout(address_width):
    return data.StructLayout({
        "we":   1,               # Write (1) or Read (0).
        "addr": address_width,   # Address (in controller words).
        "last": 1,               # Last command of a burst (used by frontends/converters).
    })


def wdata_layout(data_width):
    return data.StructLayout({
        "data": data_width,      # Write data.
        "we":   data_width//8,   # Write data byte enable.
    })


def rdata_layout(data_width):
    return data.StructLayout({
        "data": data_width,      # Read data.
    })


class NativePort(Settings):
    """User port to the DRAM controller (LiteDRAMNativePort equivalent).

    Attributes
    ----------
    cmd   : stream.Interface(cmd_layout), user -> controller
    wdata : stream.Interface(wdata_layout), user -> controller
    rdata : stream.Interface(rdata_layout), controller -> user
    """
    def __init__(self, mode, address_width, data_width, clock_domain="sync", id=0):
        self.set_attributes(locals())

        self.flush = Signal(name=f"port{id}__flush")
        self.lock  = Signal(name=f"port{id}__lock")

        self.cmd   = stream.Signature(cmd_layout(address_width)).create(path=(f"port{id}_cmd",))
        self.wdata = stream.Signature(wdata_layout(data_width)).create(path=(f"port{id}_wdata",))
        self.rdata = stream.Signature(rdata_layout(data_width)).create(path=(f"port{id}_rdata",))

    def get_bank_address(self, bank_bits, cba_shift):
        cba_upper = cba_shift + bank_bits
        return self.cmd.p.addr[cba_shift:cba_upper]

    def get_row_column_address(self, bank_bits, rca_bits, cba_shift):
        cba_upper = cba_shift + bank_bits
        if cba_shift < rca_bits:
            if cba_shift:
                return Cat(self.cmd.p.addr[:cba_shift], self.cmd.p.addr[cba_upper:])
            else:
                return self.cmd.p.addr[cba_upper:]
        else:
            return self.cmd.p.addr[:cba_shift]

    def connect(self, port):
        """Connect self (master) to port (slave). Returns list of statements."""
        return [
            port.cmd.valid.eq(self.cmd.valid),
            self.cmd.ready.eq(port.cmd.ready),
            port.cmd.payload.eq(self.cmd.payload),
            port.wdata.valid.eq(self.wdata.valid),
            self.wdata.ready.eq(port.wdata.ready),
            port.wdata.payload.eq(self.wdata.payload),
            self.rdata.valid.eq(port.rdata.valid),
            port.rdata.ready.eq(self.rdata.ready),
            self.rdata.payload.eq(port.rdata.payload),
            port.flush.eq(self.flush),
            self.lock.eq(port.lock),
        ]


# Timing Controllers -------------------------------------------------------------------------------

class tXXDController(Elaboratable):
    """Enforce a minimal delay of ``txxd`` cycles between two ``valid`` pulses."""
    def __init__(self, txxd):
        self.txxd  = txxd
        self.valid = Signal()
        self.ready = Signal(init=(txxd is None or txxd <= 1))

    def elaborate(self, platform):
        m = Module()
        txxd = self.txxd
        if txxd is not None and txxd > 1:
            count = Signal(range(max(txxd, 2)), init=txxd - 1)
            with m.If(self.valid):
                m.d.sync += count.eq(txxd - 1)
                m.d.sync += self.ready.eq((txxd - 1) == 0)
            with m.Elif(~self.ready):
                m.d.sync += count.eq(count - 1)
                with m.If(count == 1):
                    m.d.sync += self.ready.eq(1)
        elif txxd is not None:  # txxd in (0, 1): always ready
            m.d.comb += self.ready.eq(1)
        else:
            m.d.comb += self.ready.eq(1)
        return m


class tFAWController(Elaboratable):
    """Enforce that no more than 4 ``valid`` pulses occur in a sliding ``tfaw`` window."""
    def __init__(self, tfaw):
        self.tfaw  = tfaw
        self.valid = Signal()
        self.ready = Signal(init=1)

    def elaborate(self, platform):
        m = Module()
        tfaw = self.tfaw
        if tfaw is not None:
            count  = Signal(range(max(tfaw, 2)))
            window = Signal(tfaw)
            m.d.sync += window.eq(Cat(self.valid, window))
            m.d.comb += count.eq(sum(window[i] for i in range(tfaw)))
            with m.If(count < 4):
                with m.If(count == 3):
                    m.d.sync += self.ready.eq(~self.valid)
                with m.Else():
                    m.d.sync += self.ready.eq(1)
        return m
