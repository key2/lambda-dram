#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Tests for DDR2/DDR4/LPDDR4 support and multi-rank operation."""

import random

from amaranth.hdl import *
from amaranth.hdl._ir import Fragment
from amaranth.sim import Simulator

from lambda_dram.common import PhySettings
from lambda_dram.modules import (DDR2Module, DDR4Module, LPDDR4Module,
                                 _TechnologyTimings, _SpeedgradeTimings,
                                 MT47H32M16, MT40A512M16, MT53E256M16D1)
from lambda_dram.phy.model import SDRAMPHYModel
from lambda_dram.core import DRAMCore
from lambda_dram.init import (get_sdram_phy_init_sequence, get_default_lpddr4_cl_cwl,
                              MODE_REGISTER, ZQ_CALIBRATION)

from helpers import TinyDDR3, nport_write, nport_read


class TinyDDR2(DDR2Module):
    nbanks = 4
    nrows  = 2048
    ncols  = 32
    technology_timings = _TechnologyTimings(
        tREFI=64e6/8192, tWTR=(None, 7.5), tCCD=(2, None), tRRD=(None, 10))
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=15, tRCD=15, tWR=15, tRFC=(None, 105),
                                      tFAW=(None, 45), tRAS=40),
    }


class TinyDDR4(DDR4Module):
    nbanks = 8
    nrows  = 2048
    ncols  = 32
    trefi = {"1x": 64e6/8192, "2x": (64e6/8192)/2, "4x": (64e6/8192)/4}
    trfc  = {"1x": (None, 350), "2x": (None, 260), "4x": (None, 160)}
    technology_timings = _TechnologyTimings(
        tREFI=trefi, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(4, 4.9), tZQCS=(128, 80))
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=13.32, tRCD=13.32, tWR=15, tRFC=trfc,
                                      tFAW=(28, 25), tRAS=32),
    }


class TinyLPDDR4(LPDDR4Module):
    nbanks = 8
    nrows  = 2048
    ncols  = 64
    technology_timings = _TechnologyTimings(
        tREFI=32e6/8192, tWTR=(8, 10), tCCD=(32, None), tRRD=(4, 10), tZQCS=None)
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=(3, 21), tRCD=(4, 18), tWR=(4, 18),
                                      tRFC=(None, 180), tFAW=(32, 40), tRAS=(3, 42)),
    }


def pattern(i, width):
    random.seed(i)
    return random.getrandbits(width)


def run_roundtrip(module_cls, fine_refresh_mode=None, nranks=1, naddrs=12):
    """Build a core for the given module and run a write/read roundtrip."""
    kwargs = {}
    if fine_refresh_mode is not None:
        kwargs["fine_refresh_mode"] = fine_refresh_mode
    module = module_cls(100e6, "1:4" if module_cls is not TinyDDR2 else "1:2", **kwargs)
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6, nranks=nranks)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port()

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core

    dw = port.data_width
    # Spread addresses over columns/banks/rows (and ranks when nranks > 1).
    addrs = list(range(naddrs)) + [0x100 + 7*i for i in range(naddrs)]
    if nranks > 1:
        # Include the upper half of the bank space (rank 1).
        bank_bits_shift = 2  # cba_shift for these tiny modules
        addrs += [(1 << (bank_bits_shift + 2)) + i for i in range(naddrs)]

    async def tb(ctx):
        for a in addrs:
            await nport_write(ctx, port, a, pattern(a, dw))
        for a in addrs:
            rdata = await nport_read(ctx, port, a)
            assert rdata == pattern(a, dw), \
                f"{module_cls.__name__} addr {a:#x}: {rdata:#x} != {pattern(a, dw):#x}"

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    return phy, port

# DDR2 -----------------------------------------------------------------------------------------------

def test_ddr2_roundtrip():
    phy, port = run_roundtrip(TinyDDR2)
    assert phy.settings.nphases == 2
    assert port.data_width == 64


def test_ddr2_init_sequence():
    module = MT47H32M16(100e6, "1:2")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    seq, _ = get_sdram_phy_init_sequence(phy.settings, module.timing_settings)
    mrs = [s for s in seq if s.kind == "command" and s.value == MODE_REGISTER]
    # DDR2 init: EMR3, EMR2, EMR, MR+DLL-reset, MR, EMR+OCD, EMR-OCD-exit.
    assert [s.bank for s in mrs] == [3, 2, 1, 0, 0, 1, 1]
    mr = mrs[3].address
    assert mr & 0x7 == 2          # BL4
    assert (mr >> 4) & 0x7 == phy.settings.cl
    assert (mr >> 8) & 1 == 1     # DLL reset

# DDR4 -----------------------------------------------------------------------------------------------

def test_ddr4_roundtrip():
    phy, port = run_roundtrip(TinyDDR4)
    assert phy.settings.nphases == 4
    assert port.data_width == 128


def test_ddr4_fine_refresh_2x():
    module = TinyDDR4(100e6, "1:4", fine_refresh_mode="2x")
    # 2x fine refresh: half tREFI, reduced tRFC.
    module_1x = TinyDDR4(100e6, "1:4")
    assert module.timing_settings.tREFI == module_1x.timing_settings.tREFI // 2
    assert module.timing_settings.tRFC < module_1x.timing_settings.tRFC
    run_roundtrip(TinyDDR4, fine_refresh_mode="2x")


def test_ddr4_init_sequence():
    module = MT40A512M16(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6)
    seq, mr1 = get_sdram_phy_init_sequence(phy.settings, module.timing_settings)
    mrs = {s.bank: s.address for s in seq
           if s.kind == "command" and s.value == MODE_REGISTER}
    assert sorted(mrs.keys()) == [0, 1, 2, 3, 4, 5, 6]
    assert mrs[0] & 0b11 == 0        # BL8
    assert (mrs[0] >> 8) & 1 == 1    # DLL reset
    assert mrs[1] & 1 == 1           # DLL enable
    assert (mrs[5] >> 10) & 1 == 1   # DM enable
    assert (mrs[3] >> 6) & 0b111 == 0  # 1x fine refresh
    zq = [s for s in seq if s.kind == "command" and s.value == ZQ_CALIBRATION]
    assert len(zq) == 1 and zq[0].address == 0x400

# Multi-rank -----------------------------------------------------------------------------------------

def test_dual_rank_roundtrip():
    """Two ranks: data roundtrips and both ranks receive commands (cs_n decode)."""
    module = TinyDDR3(100e6, "1:4")
    phy    = SDRAMPHYModel(module, data_width=16, clk_freq=100e6, nranks=2)
    core   = DRAMCore(phy, module, 100e6)
    port   = core.crossbar.get_port()

    m = Module()
    m.submodules.phy  = phy
    m.submodules.core = core

    dw = port.data_width
    # TinyDDR3: colbits=5, align=3 -> cba_shift=2; 4 banks/rank -> 3 bank+rank bits.
    # Bank index addr[2:5]; values 4..7 select rank 1.
    rank0_addrs = [(b << 2) | 1 for b in range(4)]
    rank1_addrs = [(b << 2) | 2 for b in range(4, 8)]
    addrs = rank0_addrs + rank1_addrs

    ranks_selected = set()
    stop = {"stop": False}

    async def cs_sniffer(ctx):
        p = core.controller.dfi.phases
        sigs = []
        for ph in p:
            sigs += [ph.cs_n, ph.ras_n, ph.cas_n]
        while not stop["stop"]:
            vals = (await ctx.tick().sample(*sigs))[2:]
            for i in range(len(p)):
                cs_n, ras_n, cas_n = vals[3*i:3*i+3]
                if ras_n == 0 and cas_n == 1:  # ACT or PRE
                    for r in range(2):
                        if not (cs_n >> r) & 1:
                            ranks_selected.add(r)

    async def tb(ctx):
        for a in addrs:
            await nport_write(ctx, port, a, pattern(a, dw))
        for a in addrs:
            rdata = await nport_read(ctx, port, a)
            assert rdata == pattern(a, dw), f"addr {a:#x} mismatch"
        stop["stop"] = True

    sim = Simulator(m)
    sim.add_clock(1e-8)
    sim.add_testbench(cs_sniffer, background=True)
    sim.add_testbench(tb)
    sim.run()
    assert ranks_selected == {0, 1}, f"ranks selected: {ranks_selected}"

# LPDDR4 ---------------------------------------------------------------------------------------------

def make_lpddr4_stub_settings(sys_clk_freq=100e6):
    """PhySettings stub for an LPDDR4 1:8 PHY (controller-level support only)."""
    nphases = 8
    tck = 1/(nphases*sys_clk_freq)
    cl, cwl = get_default_lpddr4_cl_cwl(tck)
    # Dynamic (Signal) rd/wr phases, as used by LPDDR4/LPDDR5 PHYs.
    rdphase = Signal(range(nphases), init=2)
    wrphase = Signal(range(nphases), init=3)
    return PhySettings(
        phytype       = "LPDDR4SimStub",
        memtype       = "LPDDR4",
        databits      = 16,
        dfi_databits  = 32,
        nphases       = nphases,
        rdphase       = rdphase,
        wrphase       = wrphase,
        cl            = cl,
        cwl           = cwl,
        read_latency  = 10,
        write_latency = 2,
    )


def test_lpddr4_controller_elaborates():
    """LPDDR4 command set: controller + crossbar elaborate with BL16 and dynamic phases."""
    module   = TinyLPDDR4(100e6, "1:8")
    settings = make_lpddr4_stub_settings()

    class _PHYStub:
        pass
    phy = _PHYStub()
    phy.settings = settings
    from lambda_dram import dfi
    phy.dfi = dfi.Interface(
        addressbits = module.geom_settings.addressbits,
        bankbits    = module.geom_settings.bankbits,
        nranks      = 1,
        databits    = settings.dfi_databits,
        nphases     = settings.nphases)

    core = DRAMCore(phy, module, 100e6)
    port = core.crossbar.get_port()
    assert port.data_width == 32*8  # dfi_databits * nphases

    m = Module()
    m.submodules.core = core
    Fragment.get(m, None).prepare()


def test_lpddr4_init_sequence():
    module   = MT53E256M16D1(100e6, "1:8")
    settings = make_lpddr4_stub_settings()
    seq, mr  = get_sdram_phy_init_sequence(settings, module.timing_settings)
    # RL=14/WL=8 at 800 MHz -> MR2 = RL:0b010 | WL:0b010<<3.
    assert mr[2] & 0b111 == 0b010
    assert (mr[2] >> 3) & 0b111 == 0b010
    # BL16 + nWR=16 in MR1.
    assert mr[1] & 0b11 == 0b00
    assert (mr[1] >> 4) & 0b111 == 0b010
    # MRW steps use DFI bank = MR address, DFI address = opcode.
    mrw = [s for s in seq if s.kind == "command" and s.value == MODE_REGISTER]
    assert {s.bank for s in mrw} == set(mr.keys())
    for s in mrw:
        assert s.address == mr[s.bank]
    # ZQC start/latch via MPC.
    zq = [s for s in seq if s.kind == "command" and s.value == ZQ_CALIBRATION]
    assert len(zq) == 2
