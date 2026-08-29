#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Generate the Verilog core used for the Micron-model cocotb simulation.

The core is: DRAMController + Crossbar + DFIInjector + SimDDR3PHY, with the
DDR3 pads, CSR bus (init) and one native user port exposed with flat names.
"""

import argparse

from amaranth.hdl import *
from amaranth.back import verilog

from lambda_dram.modules import MT41K64M16, MT47H32M16
from lambda_dram.core import DRAMCore
from lambda_dram.phy.sim_ddr3 import SimDDR3PHY
from lambda_dram.phy.sim_ddr2 import SimDDR2PHY


class SimSoC(Elaboratable):
    def __init__(self, sys_clk_freq=100e6, memtype="DDR3"):
        if memtype == "DDR3":
            # Matches the Micron den1024Mb/x16/sg25 ddr3.v configuration.
            self.module = MT41K64M16(sys_clk_freq, "1:4", speedgrade="800")
            self.phy    = SimDDR3PHY(self.module, sys_clk_freq=sys_clk_freq)
        elif memtype == "DDR2":
            # Matches the Micron 512Mb/x16 ddr2.v configuration.
            self.module = MT47H32M16(sys_clk_freq, "1:2")
            self.phy    = SimDDR2PHY(self.module, sys_clk_freq=sys_clk_freq)
        else:
            raise ValueError(memtype)
        # Power up in software (CSR) control so CKE/RESET_N stay low until init.
        self.core   = DRAMCore(self.phy, self.module, sys_clk_freq,
                               with_dfii=True, dfii_sel_init=0)
        self.port   = self.core.crossbar.get_port()

        aw = self.port.address_width
        dw = self.port.data_width

        # Flat, cleanly-named ports for cocotb.
        self.csr_addr   = Signal(10, name="csr_addr")
        self.csr_wdata  = Signal(32, name="csr_wdata")
        self.csr_wstb   = Signal(name="csr_wstb")
        self.csr_rdata  = Signal(32, name="csr_rdata")
        self.csr_rstb   = Signal(name="csr_rstb")

        self.sys16x_clk = Signal(name="sys16x_clk")

        self.uc_valid = Signal(name="uc_valid")
        self.uc_ready = Signal(name="uc_ready")
        self.uc_we    = Signal(name="uc_we")
        self.uc_addr  = Signal(aw, name="uc_addr")
        self.uw_valid = Signal(name="uw_valid")
        self.uw_ready = Signal(name="uw_ready")
        self.uw_data  = Signal(dw, name="uw_data")
        self.uw_we    = Signal(dw//8, name="uw_we")
        self.ur_valid = Signal(name="ur_valid")
        self.ur_ready = Signal(name="ur_ready")
        self.ur_data  = Signal(dw, name="ur_data")

    def elaborate(self, platform):
        m = Module()
        cd_sys16x = ClockDomain("sys16x", reset_less=True)
        m.domains += cd_sys16x
        m.d.comb += cd_sys16x.clk.eq(self.sys16x_clk)
        m.submodules.phy  = self.phy
        m.submodules.core = self.core

        bus  = self.core.bus
        port = self.port
        m.d.comb += [
            bus.addr.eq(self.csr_addr),
            bus.w_data.eq(self.csr_wdata),
            bus.w_stb.eq(self.csr_wstb),
            bus.r_stb.eq(self.csr_rstb),
            self.csr_rdata.eq(bus.r_data),

            port.cmd.valid.eq(self.uc_valid),
            self.uc_ready.eq(port.cmd.ready),
            port.cmd.p.we.eq(self.uc_we),
            port.cmd.p.addr.eq(self.uc_addr),
            port.cmd.p.last.eq(1),
            port.wdata.valid.eq(self.uw_valid),
            self.uw_ready.eq(port.wdata.ready),
            port.wdata.p.data.eq(self.uw_data),
            port.wdata.p.we.eq(self.uw_we),
            self.ur_valid.eq(port.rdata.valid),
            port.rdata.ready.eq(self.ur_ready),
            self.ur_data.eq(port.rdata.p.data),
        ]
        return m

    def ports(self):
        phy = self.phy
        pads = [
            phy.ck, phy.ck_n, phy.cke, phy.odt,
            phy.cs_n, phy.ras_n, phy.cas_n, phy.we_n, phy.ba, phy.a,
            phy.dq_o, phy.dq_oe, phy.dq_i, phy.dqs_o, phy.dqs_oe, phy.dm_o,
        ]
        if hasattr(phy, "reset_n"):  # DDR2 has no reset pin
            pads.append(phy.reset_n)
        return [
            self.sys16x_clk,
            self.csr_addr, self.csr_wdata, self.csr_wstb, self.csr_rdata, self.csr_rstb,
            self.uc_valid, self.uc_ready, self.uc_we, self.uc_addr,
            self.uw_valid, self.uw_ready, self.uw_data, self.uw_we,
            self.ur_valid, self.ur_ready, self.ur_data,
        ] + pads


def _fix_constant_comb_blocks(src):
    """Add an `initial` copy of every `always @*` block.

    Event-driven 4-state simulators (e.g. Icarus) do not evaluate `always @*`
    at time zero; comb targets whose inputs do not toggle stay X. Executing a
    copy of each block once at time zero forces evaluation; any values that
    change as a result re-trigger the original always blocks, so the design
    settles like it would in 2-state simulation.
    """
    import re
    open_re   = re.compile(r"\b(begin|casez|casex|case)\b")
    close_re  = re.compile(r"\b(end|endcase)\b")
    always_re = re.compile(r"^always @\(?\*\)?(?P<rest>.*)$")

    lines = src.split("\n")
    out = []
    i = 0
    n = len(lines)
    while i < n:
        line = lines[i]
        out.append(line)
        s0 = line.strip()
        match = always_re.match(s0)
        if match:
            rest = match.group("rest").strip()
            depth = len(open_re.findall(rest)) - len(close_re.findall(rest))
            body = []
            # Single-line process (`always @* x = y;`): nothing more to capture.
            if rest.endswith(";") and depth == 0:
                out.append("  initial " + rest)
                i += 1
                continue
            # Multi-line process: capture until the statement/block is complete.
            j = i + 1
            while j < n:
                stmt = lines[j]
                body.append(stmt)
                s = stmt.strip()
                if s.startswith("(*"):  # attribute line
                    j += 1
                    continue
                depth += len(open_re.findall(s)) - len(close_re.findall(s))
                if depth <= 0 and (s.endswith(";") or close_re.search(s)):
                    # Unbraced if/else: an `else` continuation belongs to this body.
                    k = j + 1
                    while k < n and lines[k].strip().startswith("(*"):
                        k += 1
                    if k < n and lines[k].strip().startswith("else"):
                        j += 1
                        continue
                    break
                j += 1
            if not body or depth > 0:
                raise ValueError(
                    f"Unrecognized `always @*` process shape at line {i+1}; "
                    f"refusing to transform (fix _fix_constant_comb_blocks)")
            # Emit the body, then an initial copy of the whole process.
            out.extend(body)
            out.append("  " + s0.replace("always @*", "initial", 1)
                             .replace("always @(*)", "initial", 1))
            out.extend(body)
            i = j + 1
        else:
            i += 1
    return "\n".join(out)


def generate(path="sim_core.v", sys_clk_freq=100e6, memtype="DDR3", name="sim_core"):
    top = SimSoC(sys_clk_freq, memtype=memtype)
    out = verilog.convert(top, name=name, ports=top.ports())
    out = _fix_constant_comb_blocks(out)
    with open(path, "w") as f:
        f.write(out)
    # Return metadata needed by the testbench.
    return {
        "memtype":       memtype,
        "address_width": top.port.address_width,
        "data_width":    top.port.data_width,
        "read_latency":  top.phy.settings.read_latency,
        "rdphase":       top.phy.settings.rdphase,
        "wrphase":       top.phy.settings.wrphase,
        "cl":            top.phy.settings.cl,
        "cwl":           top.phy.settings.cwl,
        "csr_map":       csr_map(top),
    }


def csr_map(top):
    def flatten(p):
        parts = []
        for elem in p:
            if isinstance(elem, tuple):
                parts += [str(x) for x in elem]
            else:
                parts.append(str(elem))
        return "__".join(parts)
    return {flatten(info.path): info.start
            for info in top.core.bus.memory_map.all_resources()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("-o", "--output", default="sim_core.v")
    args = parser.parse_args()
    meta = generate(args.output)
    print("Generated", args.output)
    print(meta)
