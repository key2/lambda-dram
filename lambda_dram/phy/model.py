#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015-2020 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2020-2021 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

"""SDRAM simulation PHY at DFI level, tested with SDR/DDR3.

This model implements DRAM behaviour (banks/rows/columns) behind a DFI
interface, and is used to validate the controller in simulation without a
pin-level PHY.
"""

from functools import reduce
from operator import or_

from amaranth.hdl import *
from amaranth.lib.memory import Memory
from amaranth.utils import ceil_log2, exact_log2

from lambda_dram.common import (PhySettings, burst_lengths, get_default_cl_cwl, get_sys_latency,
                                get_sys_phase)
from lambda_dram import dfi

# Bank Model ---------------------------------------------------------------------------------------

class BankModel(Elaboratable):
    def __init__(self, data_width, nrows, ncols, burst_length, nphases, we_granularity, init):
        self.data_width     = data_width
        self.nrows          = nrows
        self.ncols          = ncols
        self.burst_length   = burst_length
        self.nphases        = nphases
        self.we_granularity = we_granularity
        self.init           = init

        self.activate     = Signal()
        self.activate_row = Signal(range(nrows))
        self.precharge    = Signal()

        self.write        = Signal()
        self.write_col    = Signal(range(ncols))
        self.write_data   = Signal(data_width)
        self.write_mask   = Signal(data_width//8)

        self.read         = Signal()
        self.read_col     = Signal(range(ncols))
        self.read_data    = Signal(data_width)

    def elaborate(self, platform):
        m = Module()
        data_width     = self.data_width
        nrows, ncols   = self.nrows, self.ncols
        burst_length   = self.burst_length
        nphases        = self.nphases
        we_granularity = self.we_granularity

        active = Signal()
        row    = Signal(range(nrows))

        with m.If(self.precharge):
            m.d.sync += active.eq(0)
        with m.Elif(self.activate):
            m.d.sync += [
                active.eq(1),
                row.eq(self.activate_row),
            ]

        bank_mem_len = nrows*ncols//(burst_length*nphases)
        m.submodules.mem = mem = Memory(
            shape=unsigned(data_width), depth=bank_mem_len, init=self.init or [])
        write_port = mem.write_port(granularity=we_granularity if we_granularity else None)
        read_port  = mem.read_port(domain="comb")

        wraddr = Signal(range(bank_mem_len))
        rdaddr = Signal(range(bank_mem_len))

        shift = exact_log2(burst_length*nphases)
        m.d.comb += [
            wraddr.eq(((row*ncols) | self.write_col)[shift:]),
            rdaddr.eq(((row*ncols) | self.read_col)[shift:]),
        ]

        with m.If(active):
            m.d.comb += [
                write_port.addr.eq(wraddr),
                write_port.data.eq(self.write_data),
            ]
            if we_granularity:
                m.d.comb += write_port.en.eq(
                    Cat(self.write for _ in range(data_width//8)) & ~self.write_mask)
            else:
                m.d.comb += write_port.en.eq(self.write)
            with m.If(self.read):
                m.d.comb += [
                    read_port.addr.eq(rdaddr),
                    self.read_data.eq(read_port.data),
                ]
        return m

# DFI Phase Model ----------------------------------------------------------------------------------

class DFIPhaseModel(Elaboratable):
    def __init__(self, dfi_iface, n, rank=0):
        self.phase = phase = dfi_iface.phases[n]
        self.rank  = rank

        self.bank         = phase.bank
        self.address      = phase.address

        self.wrdata       = phase.wrdata
        self.wrdata_mask  = phase.wrdata_mask

        self.rddata       = phase.rddata
        self.rddata_valid = phase.rddata_valid

        self.activate     = Signal()
        self.precharge    = Signal()
        self.write        = Signal()
        self.read         = Signal()

    def elaborate(self, platform):
        m = Module()
        phase = self.phase
        cs = ~phase.cs_n[self.rank]
        with m.If(cs & ~phase.ras_n & phase.cas_n):
            m.d.comb += [
                self.activate.eq(phase.we_n),
                self.precharge.eq(~phase.we_n),
            ]
        with m.If(cs & phase.ras_n & ~phase.cas_n):
            m.d.comb += [
                self.write.eq(~phase.we_n),
                self.read.eq(phase.we_n),
            ]
        return m

# SDRAM PHY settings -------------------------------------------------------------------------------

sdram_module_nphases = {
    "SDR":   1,
    "DDR":   2,
    "LPDDR": 2,
    "DDR2":  2,
    "DDR3":  4,
    "DDR4":  4,
}


def get_sdram_phy_settings(memtype, data_width, clk_freq, nranks=1):
    nphases = sdram_module_nphases[memtype]

    if memtype == "SDR":
        # Settings from gensdrphy
        rdphase       = 0
        wrphase       = 0
        cl            = 2
        cwl           = None
        read_latency  = 4
        write_latency = 0
    elif memtype in ["DDR", "LPDDR"]:
        # Settings from s6ddrphy
        rdphase       = 0
        wrphase       = 1
        cl            = 3
        cwl           = None
        read_latency  = 5
        write_latency = 0
    elif memtype in ["DDR2", "DDR3"]:
        # Settings from s7ddrphy
        tck             = 2/(2*nphases*clk_freq)
        cl, cwl         = get_default_cl_cwl(memtype, tck)
        cl_sys_latency  = get_sys_latency(nphases, cl)
        cwl_sys_latency = get_sys_latency(nphases, cwl)
        rdphase         = get_sys_phase(nphases, cl_sys_latency, cl)
        wrphase         = get_sys_phase(nphases, cwl_sys_latency, cwl)
        read_latency    = cl_sys_latency + 6
        write_latency   = cwl_sys_latency - 1
    elif memtype == "DDR4":
        # Settings from usddrphy
        tck             = 2/(2*nphases*clk_freq)
        cl, cwl         = get_default_cl_cwl(memtype, tck)
        cl_sys_latency  = get_sys_latency(nphases, cl)
        cwl_sys_latency = get_sys_latency(nphases, cwl)
        rdphase         = get_sys_phase(nphases, cl_sys_latency, cl)
        wrphase         = get_sys_phase(nphases, cwl_sys_latency, cwl)
        read_latency    = cl_sys_latency + 5
        write_latency   = cwl_sys_latency - 1
    else:
        raise ValueError(memtype)

    return PhySettings(
        phytype       = "SDRAMPHYModel",
        memtype       = memtype,
        databits      = data_width,
        dfi_databits  = data_width if memtype == "SDR" else 2*data_width,
        nranks        = nranks,
        nphases       = nphases,
        rdphase       = rdphase,
        wrphase       = wrphase,
        cl            = cl,
        cwl           = cwl,
        read_latency  = read_latency,
        write_latency = write_latency,
    )

# SDRAM PHY Model ----------------------------------------------------------------------------------

class SDRAMPHYModel(Elaboratable):
    """DFI-level DRAM model.

    Parameters
    ----------
    module : SDRAMModule
        Simulated module (geometry + timings).
    settings : PhySettings
        PHY settings; generated with :func:`get_sdram_phy_settings` if None.
    """
    def __init__(self, module, settings=None, data_width=None, clk_freq=100e6,
                 we_granularity=8, init=None, nranks=1):
        # PHY settings -----------------------------------------------------------------------------
        if settings is None:
            assert data_width is not None
            settings = get_sdram_phy_settings(
                memtype    = module.memtype,
                data_width = data_width,
                clk_freq   = clk_freq,
                nranks     = nranks,
            )

        self.settings       = settings
        self.module         = module
        self.we_granularity = we_granularity
        self.init           = init or []

        # Burst length in *phases per sys clk edge* (DFI transfers per phase).
        self.burst_length = {
            "SDR":   1,
            "DDR":   2,
            "LPDDR": 2,
            "DDR2":  2,
            "DDR3":  2,
            "DDR4":  2,
        }[settings.memtype]

        # DFI Interface ----------------------------------------------------------------------------
        self.dfi = dfi.Interface(
            addressbits = module.geom_settings.addressbits,
            bankbits    = module.geom_settings.bankbits,
            nranks      = settings.nranks,
            databits    = settings.dfi_databits,
            nphases     = settings.nphases,
        )

    def elaborate(self, platform):
        m = Module()
        settings = self.settings

        nphases    = settings.nphases
        nranks     = settings.nranks
        bankbits   = self.module.geom_settings.bankbits
        rowbits    = self.module.geom_settings.rowbits
        colbits    = self.module.geom_settings.colbits
        nbanks     = 2**bankbits
        nrows      = 2**rowbits
        ncols      = 2**colbits
        data_width = settings.dfi_databits*settings.nphases

        # Per-rank DFI phase decoders and banks ------------------------------------------------------
        all_banks  = []
        all_phases = []
        for nr in range(nranks):
            phases = [DFIPhaseModel(self.dfi, n, rank=nr) for n in range(nphases)]
            for n, phase in enumerate(phases):
                m.submodules[f"rank{nr}_phase{n}"] = phase
            banks = [BankModel(
                data_width     = data_width,
                nrows          = nrows,
                ncols          = ncols,
                burst_length   = self.burst_length,
                nphases        = nphases,
                we_granularity = self.we_granularity,
                init           = None) for i in range(nbanks)]
            for n, bank in enumerate(banks):
                m.submodules[f"rank{nr}_bank{n}"] = bank
            all_phases.append(phases)
            all_banks += banks
            self._connect_rank(m, settings, phases, banks, nb_prefix=f"rank{nr}",
                               ncols=ncols)

        # Connect banks to DFI phases (read datapath, ORed across all ranks) -----------------------
        phases0 = all_phases[0]
        banks_read      = Signal()
        banks_read_data = Signal(data_width)
        m.d.comb += [
            banks_read.eq(reduce(or_, [bank.read for bank in all_banks])),
            banks_read_data.eq(reduce(or_, [bank.read_data for bank in all_banks])),
        ]

        # Simulate read latency --------------------------------------------------------------------
        for i in range(settings.read_latency):
            new_banks_read      = Signal(name=f"banks_read_d{i+1}")
            new_banks_read_data = Signal(data_width, name=f"banks_read_data_d{i+1}")
            m.d.sync += [
                new_banks_read.eq(banks_read),
                new_banks_read_data.eq(banks_read_data),
            ]
            banks_read      = new_banks_read
            banks_read_data = new_banks_read_data

        m.d.comb += [
            Cat(phase.rddata_valid for phase in phases0).eq(
                Cat(banks_read for _ in phases0)),
            Cat(phase.rddata for phase in phases0).eq(banks_read_data),
        ]
        return m

    def _connect_rank(self, m, settings, phases, banks, nb_prefix, ncols):
        """Connect one rank's DFI phase decoders to its banks (CMDs, write datapath)."""
        for nb, bank in enumerate(banks):
            # Bank activate
            activates = Signal(len(phases))
            m.d.comb += activates.eq(Cat(phase.activate for phase in phases))
            with m.Switch(activates):
                for np_, phase in enumerate(phases):
                    with m.Case(2**np_):
                        m.d.comb += [
                            bank.activate.eq(phase.bank == nb),
                            bank.activate_row.eq(phase.address),
                        ]

            # Bank precharge
            precharges = Signal(len(phases))
            m.d.comb += precharges.eq(Cat(phase.precharge for phase in phases))
            with m.Switch(precharges):
                for np_, phase in enumerate(phases):
                    with m.Case(2**np_):
                        m.d.comb += bank.precharge.eq((phase.bank == nb) | phase.address[10])

            # Bank writes
            bank_write     = Signal(name=f"bank{nb}_write")
            bank_write_col = Signal(range(ncols), name=f"bank{nb}_write_col")
            writes = Signal(len(phases))
            m.d.comb += writes.eq(Cat(phase.write for phase in phases))
            with m.Switch(writes):
                for np_, phase in enumerate(phases):
                    with m.Case(2**np_):
                        m.d.comb += [
                            bank_write.eq(phase.bank == nb),
                            bank_write_col.eq(phase.address),
                        ]
            m.d.comb += [
                bank.write_data.eq(Cat(phase.wrdata for phase in phases)),
                bank.write_mask.eq(Cat(phase.wrdata_mask for phase in phases)),
            ]

            # Simulate write latency
            for i in range(settings.write_latency):
                new_bank_write     = Signal(name=f"bank{nb}_write_d{i+1}")
                new_bank_write_col = Signal(range(ncols), name=f"bank{nb}_write_col_d{i+1}")
                m.d.sync += [
                    new_bank_write.eq(bank_write),
                    new_bank_write_col.eq(bank_write_col),
                ]
                bank_write     = new_bank_write
                bank_write_col = new_bank_write_col

            m.d.comb += [
                bank.write.eq(bank_write),
                bank.write_col.eq(bank_write_col),
            ]

            # Bank reads
            reads = Signal(len(phases))
            m.d.comb += reads.eq(Cat(phase.read for phase in phases))
            with m.Switch(reads):
                for np_, phase in enumerate(phases):
                    with m.Case(2**np_):
                        m.d.comb += [
                            bank.read.eq(phase.bank == nb),
                            bank.read_col.eq(phase.address),
                        ]
