#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Generate a standalone Verilog DRAM controller core (mini `litedram_gen` equivalent).

The core contains: DRAMController + Crossbar + DFIInjector + Wishbone frontend.
Exposed ports: Wishbone slave (user), CSR bus (init/control), DFI (to your PHY).

Example:
    python3 examples/gen_standalone_core.py --module MT41K128M16 --sys-clk-freq 100e6 -o core.v
"""

import argparse
import sys

from amaranth.hdl import *
from amaranth.back import verilog
from amaranth.utils import exact_log2

from amaranth_soc import wishbone

from lambda_dram import modules as dram_modules
from lambda_dram.core import DRAMCore
from lambda_dram.phy.model import get_sdram_phy_settings
from lambda_dram import dfi
from lambda_dram.frontend.wishbone import Wishbone2Native


class _PHYStub:
    """Settings + DFI stand-in for an external PHY driven through the exposed DFI ports."""
    def __init__(self, settings, module):
        self.settings = settings
        self.dfi = dfi.Interface(
            addressbits = module.geom_settings.addressbits,
            bankbits    = module.geom_settings.bankbits,
            nranks      = settings.nranks,
            databits    = settings.dfi_databits,
            nphases     = settings.nphases)


class StandaloneCore(Elaboratable):
    def __init__(self, module_name="MT41K128M16", sys_clk_freq=100e6, data_width=16,
                 wb_data_width=32):
        module_cls = getattr(dram_modules, module_name)
        self.module = module_cls(sys_clk_freq, "1:4")
        settings = get_sdram_phy_settings(self.module.memtype, data_width, sys_clk_freq)
        self.phy  = _PHYStub(settings, self.module)
        # Power up in software (CSR) control: CKE/RESET_N stay low until the host
        # runs the DRAM init sequence (lambda_dram.init) and then writes
        # control.sel=1 to hand over to the memory controller. Powering up in
        # hardware control would drive CKE high/RESET_N deasserted immediately,
        # violating the JEDEC DDR3 power-up sequence.
        self.core = DRAMCore(self.phy, self.module, sys_clk_freq,
                             with_dfii=True, dfii_sel_init=0)
        self.port = self.core.crossbar.get_port()
        ratio = self.port.data_width // wb_data_width
        self.wb = wishbone.Interface(
            addr_width  = self.port.address_width + exact_log2(ratio),
            data_width  = wb_data_width,
            granularity = 8,
            path        = ("user_port",))
        self.bridge = Wishbone2Native(self.wb, self.port)

    def elaborate(self, platform):
        m = Module()
        m.submodules.core   = self.core
        m.submodules.bridge = self.bridge
        return m

    def ports(self):
        r = []
        # Wishbone user port.
        for name in ["adr", "dat_w", "dat_r", "sel", "cyc", "stb", "we", "ack"]:
            r.append(getattr(self.wb, name))
        # CSR bus (DRAM init).
        bus = self.core.bus
        for name in ["addr", "r_data", "r_stb", "w_data", "w_stb"]:
            r.append(getattr(bus, name))
        # DFI (to the PHY).
        for _, sig in self.phy.dfi.get_standard_names():
            r.append(sig)
        return r


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--module",       default="MT41K128M16", help="DRAM module name")
    parser.add_argument("--sys-clk-freq", default=100e6, type=float, help="System clock frequency")
    parser.add_argument("--data-width",   default=16, type=int, help="DRAM DQ width")
    parser.add_argument("--wb-data-width", default=32, type=int, help="Wishbone data width")
    parser.add_argument("-o", "--output", default="lambda_dram_core.v", help="Output file")
    args = parser.parse_args()

    top = StandaloneCore(
        module_name   = args.module,
        sys_clk_freq  = args.sys_clk_freq,
        data_width    = args.data_width,
        wb_data_width = args.wb_data_width)
    output = verilog.convert(top, name="lambda_dram_core", ports=top.ports())
    with open(args.output, "w") as f:
        f.write(output)
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
