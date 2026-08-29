#!/usr/bin/env python3
#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Build and run the Micron model validation (cocotb + Icarus Verilog).

Validates the full controller + DFI injector + pin-level PHY stack against the
Micron behavioral DRAM models:
- DDR3: ddr3-sdram-verilog-model/ (1Gb x16, sg25 = DDR3-800 CL6)
- DDR2: 3944512mb-ddr2/ (512Mb x16, sg25 = DDR2-800, run at DDR2-400/CL3)

Usage: python3 sim/run_micron.py [--memtype ddr3|ddr2] [--waves]
"""

import argparse
import json
import re
import sys
from pathlib import Path

SIM_DIR   = Path(__file__).parent.resolve()
REPO_DIR  = SIM_DIR.parent
BUILD_DIR = SIM_DIR / "sim_build"

sys.path.insert(0, str(REPO_DIR))

CONFIGS = {
    "ddr3": {
        "memtype":   "DDR3",
        "model_dir": REPO_DIR / "ddr3-sdram-verilog-model",
        "model":     "ddr3.v",
        "defines":   {"den1024Mb": 1, "sg25": 1, "x16": 1},
        "core_name": "sim_core",
        "wrapper":   "tb_top.v",
        "toplevel":  "tb_top",
        "test_mod":  "tb_micron",
    },
    "ddr2": {
        "memtype":   "DDR2",
        "model_dir": REPO_DIR / "3944512mb-ddr2",
        "model":     "ddr2.v",
        "defines":   {"sg25": 1, "x16": 1},
        "core_name": "sim_core_ddr2",
        "wrapper":   "tb_top_ddr2.v",
        "toplevel":  "tb_top_ddr2",
        "test_mod":  "tb_micron_ddr2",
    },
}


def patch_model_for_icarus(model_dir, model, out_path):
    """Merge legacy `input i; reg [n:0] i;` task ports that Icarus rejects.

    The vendored model stays pristine; the patched copy lives in the build dir.
    """
    src = (model_dir / model).read_text()
    src, npatched = re.subn(r"input i;\n(\s*)reg (\[\d+:0\]) i;", r"input \2 i;", src)
    assert npatched in (0, 5), f"unexpected {model} patch count: {npatched}"
    out_path.write_text(src)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--memtype", choices=["ddr3", "ddr2"], default="ddr3")
    parser.add_argument("--waves", action="store_true", help="Dump waveforms")
    args = parser.parse_args()
    cfg = CONFIGS[args.memtype]

    from cocotb_tools.runner import get_runner
    from gen_sim_core import generate, SimSoC
    from lambda_dram.init import get_sdram_phy_init_sequence, MODE_REGISTER

    BUILD_DIR.mkdir(exist_ok=True)
    core_v = BUILD_DIR / f"{cfg['core_name']}.v"
    meta = generate(str(core_v), memtype=cfg["memtype"], name=cfg["core_name"])

    model_v = BUILD_DIR / f"{Path(cfg['model']).stem}_icarus.v"
    patch_model_for_icarus(cfg["model_dir"], cfg["model"], model_v)

    # Extract the mode register values from the *actual* init sequence so the
    # testbench always programs exactly what production init would program
    # (used by the DDR3 testbench; the DDR2 one runs the sequence directly).
    top = SimSoC(memtype=cfg["memtype"])
    if cfg["memtype"] == "DDR3":
        top.phy.settings.add_electrical_settings(
            rtt_nom="disabled", rtt_wr="60ohm", ron="34ohm")
    init_sequence, _ = get_sdram_phy_init_sequence(
        top.phy.settings, top.module.timing_settings)
    meta["mrs"] = {f"mr{step.bank}": step.address
                   for step in init_sequence
                   if step.kind == "command" and step.value == MODE_REGISTER}

    runner = get_runner("icarus")
    runner.build(
        verilog_sources=[str(core_v), str(SIM_DIR / cfg["wrapper"]), str(model_v)],
        includes=[str(cfg["model_dir"])],
        defines=cfg["defines"],
        hdl_toplevel=cfg["toplevel"],
        build_dir=str(BUILD_DIR),
        timescale=("1ps", "1ps"),
        waves=args.waves,
    )
    runner.test(
        hdl_toplevel=cfg["toplevel"],
        test_module=cfg["test_mod"],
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
