#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Pytest wrappers for the Micron model validations (cocotb + Icarus).

These are the heavyweight system tests: real DRAM initialization + traffic
against the Micron behavioral models, which check all protocol/timing rules.
Requires ``iverilog``; skipped when unavailable.
"""

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).parent.parent

# The Micron models are proprietary and not redistributed with this repository;
# download them from micron.com into the directories below to enable the tests.
MODELS = {
    "ddr3": REPO / "ddr3-sdram-verilog-model" / "ddr3.v",
    "ddr2": REPO / "3944512mb-ddr2" / "ddr2.v",
}


def run_validation(memtype):
    result = subprocess.run(
        [sys.executable, str(REPO / "sim" / "run_micron.py"), "--memtype", memtype],
        capture_output=True, text=True, timeout=600)
    output = result.stdout + result.stderr
    assert result.returncode == 0, f"runner failed:\n{output[-4000:]}"
    # The Micron models print ERROR lines on any protocol/timing violation.
    errors = [l for l in output.splitlines() if " ERROR" in l]
    assert not errors, "Micron model reported errors:\n" + "\n".join(errors[:20])
    assert "MICRON_TB_PASS" in output, f"testbench did not pass:\n{output[-4000:]}"


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="iverilog not installed")
@pytest.mark.skipif(not MODELS["ddr3"].exists(), reason="Micron DDR3 model not present")
def test_micron_ddr3_validation():
    run_validation("ddr3")


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="iverilog not installed")
@pytest.mark.skipif(not MODELS["ddr2"].exists(), reason="Micron DDR2 model not present")
def test_micron_ddr2_validation():
    run_validation("ddr2")
