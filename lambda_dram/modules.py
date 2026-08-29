#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# Based on LiteDRAM:
# Copyright (c) 2015 Sebastien Bourdeauducq <sb@m-labs.hk>
# Copyright (c) 2015-2019 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2020-2021 Antmicro <www.antmicro.com>
# SPDX-License-Identifier: BSD-2-Clause

"""SDRAM module geometry and timings database (DDR3-focused subset)."""

from math import ceil
from collections import namedtuple

from amaranth.utils import exact_log2

from lambda_dram.common import Settings, GeomSettings, TimingSettings

# Timings ------------------------------------------------------------------------------------------

_technology_timings = ["tREFI", "tWTR", "tCCD", "tRRD", "tZQCS"]


class _TechnologyTimings(Settings):
    def __init__(self, tREFI, tWTR, tCCD, tRRD, tZQCS=None):
        self.set_attributes(locals())


_speedgrade_timings = ["tRP", "tRCD", "tWR", "tRFC", "tFAW", "tRAS"]


class _SpeedgradeTimings(Settings):
    def __init__(self, tRP, tRCD, tWR, tRFC, tFAW, tRAS):
        self.set_attributes(locals())

# SDRAMModule --------------------------------------------------------------------------------------

Frac = namedtuple("Frac", ["num", "denom"])


class Timing(namedtuple("Timing", ["ck", "ns"])):
    def __add__(self, other):
        return Timing(self.ck + other.ck, self.ns + other.ns)


class SDRAMModule:
    """SDRAM module geometry and timings.

    The controller has to ensure that all geometry and timing parameters are
    fulfilled. Timing parameters can be expressed in ns, in SDRAM clock cycles
    or both, and the controller needs to use the greater value.
    """
    registered = False

    def __init__(self, clk_freq, rate, speedgrade=None, fine_refresh_mode=None):
        self.clk_freq      = clk_freq
        self.rate          = rate
        self.speedgrade    = speedgrade
        self.geom_settings = GeomSettings(
            bankbits = exact_log2(self.nbanks),
            rowbits  = exact_log2(self.nrows),
            colbits  = exact_log2(self.ncols),
        )
        assert not (self.memtype != "DDR4" and fine_refresh_mode is not None)
        assert fine_refresh_mode in [None, "1x", "2x", "4x"]
        if (fine_refresh_mode is None) and (self.memtype == "DDR4"):
            fine_refresh_mode = "1x"
        self.timing_settings = TimingSettings(
            tRP   = self.ck_ns_to_cycles(self.get("tRP")),
            tRCD  = self.ck_ns_to_cycles(self.get("tRCD")),
            tWR   = self.ck_ns_to_cycles(self.get("tWR")),
            tREFI = self.ck_ns_to_cycles(self.get("tREFI", fine_refresh_mode), margin=False),
            tRFC  = self.ck_ns_to_cycles(self.get("tRFC", fine_refresh_mode)),
            tWTR  = self.ck_ns_to_cycles(self.get("tWTR")),
            tFAW  = None if self.get("tFAW") is None else self.ck_ns_to_cycles(self.get("tFAW")),
            tCCD  = None if self.get("tCCD") is None else self.ck_ns_to_cycles(self.get("tCCD")),
            tRRD  = None if self.get("tRRD") is None else self.ck_ns_to_cycles(self.get("tRRD")),
            tRC   = None if self.get("tRAS") is None else self.ck_ns_to_cycles(self.get("tRP") + self.get("tRAS")),
            tRAS  = None if self.get("tRAS") is None else self.ck_ns_to_cycles(self.get("tRAS")),
            tZQCS = None if self.get("tZQCS") is None else self.ck_ns_to_cycles(self.get("tZQCS")),
        )
        self.timing_settings.fine_refresh_mode = fine_refresh_mode

    def get(self, name, key=None):
        assert name in _speedgrade_timings + _technology_timings, "Unknown name: {}".format(name)
        timing = self.get_timing(name)
        if timing is None:
            return None
        if (timing is not None) and (key is not None):
            if isinstance(timing, dict):
                timing = timing[key]
        if isinstance(timing, tuple):
            ck, ns = timing
        else:
            ck, ns = 0, timing
        ck = ck or 0
        ns = ns or 0
        return Timing(ck, ns)

    def get_timing(self, name):
        if name in _speedgrade_timings:
            return self.get_speedgrade_timing(name)
        return self.get_technology_timing(name)

    def get_speedgrade_timing(self, name):
        if hasattr(self, "speedgrade_timings"):
            speedgrade = "default" if self.speedgrade is None else self.speedgrade
            return getattr(self.speedgrade_timings[speedgrade], name)
        name = name + "_" + self.speedgrade if self.speedgrade is not None else name
        return getattr(self, name, None)

    def get_technology_timing(self, name):
        if hasattr(self, "technology_timings"):
            return getattr(self.technology_timings, name)
        return getattr(self, name, None)

    def ns_to_cycles(self, t, margin=True):
        clk_period_ns = 1e9/self.clk_freq
        t += self.margin if margin else 0
        return ceil(t/clk_period_ns)

    def ck_to_cycles(self, c):
        return ceil(c/self.rate_frac.denom)

    def ck_ns_to_cycles(self, timing, **kwargs):
        return max(self.ck_to_cycles(timing.ck), self.ns_to_cycles(timing.ns, **kwargs))

    @property
    def rate_frac(self):
        num, denom = map(int, self.rate.split(":"))
        assert num == 1, "Rate: numerator must be 1: {}".format(self.rate)
        return Frac(num, denom)

    @property
    def margin(self):
        clk_period_ns = 1e9 / self.clk_freq
        frac = self.rate_frac
        return clk_period_ns * (1 - frac.num/frac.denom)


class SDRAMRegisteredModule(SDRAMModule):
    registered = True

# SDR ----------------------------------------------------------------------------------------------

class SDRModule(SDRAMModule):
    memtype = "SDR"


class IS42S16160(SDRModule):
    # geometry
    nbanks = 4
    nrows  = 8192
    ncols  = 512
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(2, None), tCCD=(1, None), tRRD=None)
    speedgrade_timings = {"default": _SpeedgradeTimings(tRP=20, tRCD=20, tWR=20, tRFC=(None, 70), tFAW=None, tRAS=None)}


class MT48LC16M16(SDRModule):
    # geometry
    nbanks = 4
    nrows  = 8192
    ncols  = 512
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(2, None), tCCD=(1, None), tRRD=(None, 15))
    speedgrade_timings = {"default": _SpeedgradeTimings(tRP=20, tRCD=20, tWR=15, tRFC=(None, 66), tFAW=None, tRAS=44)}

# DDR2 ---------------------------------------------------------------------------------------------

class DDR2Module(SDRAMModule):
    memtype = "DDR2"


class MT47H32M16(DDR2Module):
    # Micron 512Mb (32M x16). geometry
    nbanks = 4
    nrows  = 8192
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(None, 7.5), tCCD=(2, None), tRRD=(None, 10))
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=15, tRCD=15, tWR=15, tRFC=(None, 105), tFAW=(None, 45), tRAS=40),
    }


class MT47H64M16(DDR2Module):
    # Micron 1Gb (64M x16). geometry
    nbanks = 8
    nrows  = 8192
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(None, 7.5), tCCD=(2, None), tRRD=None)
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=15, tRCD=15, tWR=15, tRFC=(None, 127.5), tFAW=None, tRAS=None),
    }


class P3R1GE4JGF(DDR2Module):
    # Elpida 1Gb (64M x16). geometry
    nbanks = 8
    nrows  = 8192
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(None, 7.5), tCCD=(2, None), tRRD=None)
    speedgrade_timings = {
        "default": _SpeedgradeTimings(tRP=12.5, tRCD=12.5, tWR=15, tRFC=(None, 127.5), tFAW=None, tRAS=None),
    }

# DDR3 (SDRAM memory modules, tCK ~ 1.25 to 2.5ns) --------------------------------------------------

class DDR3Module(SDRAMModule):
    memtype = "DDR3"


class MT41K64M16(DDR3Module):
    # Micron 1Gb (64M x16). geometry
    nbanks = 8
    nrows  = 8192
    ncols  = 1024
    # timings
    # JEDEC DDR3 x16 organisation requires the 6 nCK tRRD floor (vs 4 nCK for x4/x8).
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 10), tZQCS=(64, 80))
    speedgrade_timings = {
        "800":  _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(64,  None), tFAW=(None, 50), tRAS=37.5),
        "1066": _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(86,  None), tFAW=(None, 50), tRAS=37.5),
        "1333": _SpeedgradeTimings(tRP=13.5,  tRCD=13.5,  tWR=13.5,  tRFC=(107, None), tFAW=(None, 45), tRAS=36),
        "1600": _SpeedgradeTimings(tRP=13.75, tRCD=13.75, tWR=13.75, tRFC=(128, None), tFAW=(None, 40), tRAS=35),
    }
    speedgrade_timings["default"] = speedgrade_timings["1600"]


class MT41J128M16(DDR3Module):
    # Micron 2Gb (128M x16). geometry
    nbanks = 8
    nrows  = 16384
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 10), tZQCS=(64, 80))
    speedgrade_timings = {
        "800":  _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(64, None),  tFAW=(None, 50), tRAS=37.5),
        "1066": _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(86, None),  tFAW=(None, 50), tRAS=37.5),
        "1333": _SpeedgradeTimings(tRP=13.5,  tRCD=13.5,  tWR=13.5,  tRFC=(107, None), tFAW=(None, 45), tRAS=36),
        "1600": _SpeedgradeTimings(tRP=13.75, tRCD=13.75, tWR=13.75, tRFC=(128, None), tFAW=(None, 40), tRAS=35),
    }
    speedgrade_timings["default"] = speedgrade_timings["1600"]


class MT41K128M16(MT41J128M16):
    pass


class MT41J256M16(DDR3Module):
    # Micron 4Gb (256M x16). geometry
    nbanks = 8
    nrows  = 32768
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 10), tZQCS=(64, 80))
    speedgrade_timings = {
        "800":  _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(139, None), tFAW=(None, 50), tRAS=37.5),
        "1066": _SpeedgradeTimings(tRP=13.1,  tRCD=13.1,  tWR=13.1,  tRFC=(138, None), tFAW=(None, 50), tRAS=37.5),
        "1333": _SpeedgradeTimings(tRP=13.5,  tRCD=13.5,  tWR=13.5,  tRFC=(174, None), tFAW=(None, 45), tRAS=36),
        "1600": _SpeedgradeTimings(tRP=13.75, tRCD=13.75, tWR=13.75, tRFC=(208, None), tFAW=(None, 40), tRAS=35),
    }
    speedgrade_timings["default"] = speedgrade_timings["1600"]


class MT41K256M16(MT41J256M16):
    pass


class MT41J512M16(DDR3Module):
    # Micron 8Gb (512M x16). geometry
    nbanks = 8
    nrows  = 65536
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 10), tZQCS=(64, 80))
    speedgrade_timings = {
        "1600": _SpeedgradeTimings(tRP=13.75, tRCD=13.75, tWR=13.75, tRFC=(280, None), tFAW=(None, 40), tRAS=39),
    }
    speedgrade_timings["default"] = speedgrade_timings["1600"]


class MT41K512M16(MT41J512M16):
    pass


class H5TQ4G63CFR(DDR3Module):
    # Hynix 4Gb (256M x16). geometry
    nbanks = 8
    nrows  = 32768
    ncols  = 1024
    # timings
    technology_timings = _TechnologyTimings(tREFI=64e6/8192, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(6, 7.5), tZQCS=(64, 80))
    speedgrade_timings = {
        "1066": _SpeedgradeTimings(tRP=13.125, tRCD=13.125, tWR=15, tRFC=(139, None), tFAW=(27, 50), tRAS=37.5),
        "1333": _SpeedgradeTimings(tRP=13.5,   tRCD=13.5,   tWR=15, tRFC=(174, None), tFAW=(30, 45), tRAS=36),
        "1600": _SpeedgradeTimings(tRP=13.75,  tRCD=13.75,  tWR=15, tRFC=(208, None), tFAW=(32, 40), tRAS=35),
        "1866": _SpeedgradeTimings(tRP=13.91,  tRCD=13.91,  tWR=15, tRFC=(243, None), tFAW=(33, 36), tRAS=34),
    }
    speedgrade_timings["default"] = speedgrade_timings["1600"]


class H5TQ4G63EFR(H5TQ4G63CFR):
    # Hynix 4Gb (256M x16), Sipeed Tang Mega 138K (Pro) Dock DDR3.
    pass

# DDR4 ---------------------------------------------------------------------------------------------

class DDR4Module(SDRAMModule):
    memtype = "DDR4"


class MT40A512M16(DDR4Module):
    # Micron 8Gb (512M x16). geometry
    ngroupbanks = 4
    ngroups     = 2
    nbanks      = ngroups * ngroupbanks
    nrows       = 65536
    ncols       = 1024
    # timings
    trefi = {"1x": 64e6/8192,   "2x": (64e6/8192)/2, "4x": (64e6/8192)/4}
    trfc  = {"1x": (None, 350), "2x": (None, 260),   "4x": (None, 160)}
    technology_timings = _TechnologyTimings(tREFI=trefi, tWTR=(4, 7.5), tCCD=(4, None), tRRD=(4, 4.9), tZQCS=(128, 80))
    speedgrade_timings = {
        # JEDEC DDR4 x16 organisation requires the 28 nCK tFAW floor (vs 20 nCK for x4/x8).
        "2400": _SpeedgradeTimings(tRP=13.32, tRCD=13.32, tWR=15, tRFC=trfc, tFAW=(28, 25), tRAS=32),
    }
    speedgrade_timings["default"] = speedgrade_timings["2400"]

# LPDDR4 -------------------------------------------------------------------------------------------

class LPDDR4Module(SDRAMModule):
    memtype = "LPDDR4"


class MT53E256M16D1(LPDDR4Module):
    # Micron 4Gb (256M x16). geometry
    nbanks = 8
    nrows  = 32768
    ncols  = 1024
    # timings
    # Masked writes require tCCDMW=32 (tCCD=8 for regular writes).
    tccd = {"write": (8, None), "masked-write": (32, None)}
    technology_timings = _TechnologyTimings(
        tREFI=32e6/8192, tWTR=(8, 10), tCCD=tccd["masked-write"], tRRD=(4, 10), tZQCS=None)
    speedgrade_timings = {
        # LPDDR4 8-bank tFAW per JESD209-4: max(32 nCK, 40 ns).
        "1866": _SpeedgradeTimings(tRP=(3, 21), tRCD=(4, 18), tWR=(4, 18), tRFC=(None, 180),
                                   tFAW=(32, 40), tRAS=(3, 42)),
    }
    speedgrade_timings["default"] = speedgrade_timings["1866"]
