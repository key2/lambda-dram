#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Elaboration test for the standalone core generator."""

import sys
import os

from amaranth.hdl import *
from amaranth.hdl._ir import Fragment

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "examples"))

from gen_standalone_core import StandaloneCore


def test_standalone_core_elaborates():
    top = StandaloneCore(module_name="MT41K128M16", sys_clk_freq=100e6)
    Fragment.get(top, None).prepare()


def test_standalone_core_h5tq4g63efr():
    # Tang Mega 138K Pro Dock DDR3.
    top = StandaloneCore(module_name="H5TQ4G63EFR", sys_clk_freq=100e6)
    Fragment.get(top, None).prepare()
