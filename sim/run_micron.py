#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Build and run the Micron DDR3 model validation (cocotb + Icarus Verilog).

Usage: python3 sim/run_micron.py [--waves]
"""

import argparse
import json
import os
import sys
from pathlib import Path

SIM_DIR   = Path(__file__).parent.resolve()
REPO_DIR  = SIM_DIR.parent
MODEL_DIR = REPO_DIR / "ddr3-sdram-verilog-model"
BUILD_DIR = SIM_DIR / "sim_build"

sys.path.insert(0, str(REPO_DIR))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--waves", action="store_true", help="Dump waveforms")
    args = parser.parse_args()

    from cocotb_tools.runner import get_runner
    from gen_sim_core import generate, SimSoC
    from lambda_dram.init import get_ddr3_phy_init_sequence, MODE_REGISTER

    BUILD_DIR.mkdir(exist_ok=True)
    core_v = BUILD_DIR / "sim_core.v"
    meta = generate(str(core_v))

    # Icarus compatibility: the Micron model declares task ports in the legacy
    # `input i; reg [n:0] i;` style that Icarus rejects. Patch a *copy* in the
    # build directory (the vendored model stays pristine).
    import re
    model_src = (MODEL_DIR / "ddr3.v").read_text()
    model_src, npatched = re.subn(r"input i;\n(\s*)reg (\[\d+:0\]) i;",
                                  r"input \2 i;", model_src)
    assert npatched in (0, 5), f"unexpected ddr3.v patch count: {npatched}"
    ddr3_v = BUILD_DIR / "ddr3_icarus.v"
    ddr3_v.write_text(model_src)

    # Extract the DDR3 mode register values from the *actual* init sequence so the
    # testbench always programs exactly what production init would program.
    top = SimSoC()
    top.phy.settings.add_electrical_settings(rtt_nom="disabled", rtt_wr="60ohm", ron="34ohm")
    init_sequence, _ = get_ddr3_phy_init_sequence(top.phy.settings, top.module.timing_settings)
    meta["mrs"] = {f"mr{step.bank}": step.address
                   for step in init_sequence
                   if step.kind == "command" and step.value == MODE_REGISTER}

    runner = get_runner("icarus")
    runner.build(
        verilog_sources=[str(core_v), str(SIM_DIR / "tb_top.v"), str(ddr3_v)],
        includes=[str(MODEL_DIR)],
        defines={"den1024Mb": 1, "sg25": 1, "x16": 1},
        hdl_toplevel="tb_top",
        build_dir=str(BUILD_DIR),
        timescale=("1ps", "1ps"),
        waves=args.waves,
    )
    runner.test(
        hdl_toplevel="tb_top",
        test_module="tb_micron",
        test_dir=str(SIM_DIR),
        build_dir=str(BUILD_DIR),
        extra_env={
            "LAMBDA_DRAM_PARAMS": json.dumps(meta),
            "PYTHONPATH": f"{REPO_DIR}:{SIM_DIR}",
        },
        waves=args.waves,
        timescale=("1ps", "1ps"),
    )


if __name__ == "__main__":
    main()
