#
# This file is part of lambda-dram, an Amaranth port of LiteDRAM.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Pytest wrapper for the Micron DDR3 model validation (cocotb + Icarus).

This is the heavyweight system test: real DDR3 initialization + traffic
against the Micron behavioral model, which checks all DRAM protocol/timing
rules. Requires ``iverilog``; skipped when unavailable.
"""

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).parent.parent

# The Micron model is proprietary and not redistributed with this repository;
# download it from micron.com (DDR3 SDRAM Verilog model) into
# ddr3-sdram-verilog-model/ to enable this test.
MODEL = REPO / "ddr3-sdram-verilog-model" / "ddr3.v"


@pytest.mark.skipif(shutil.which("iverilog") is None, reason="iverilog not installed")
@pytest.mark.skipif(not MODEL.exists(), reason="Micron DDR3 model not present")
def test_micron_ddr3_validation():
    result = subprocess.run(
        [sys.executable, str(REPO / "sim" / "run_micron.py")],
        capture_output=True, text=True, timeout=600)
    output = result.stdout + result.stderr
    assert result.returncode == 0, f"runner failed:\n{output[-4000:]}"
    # The Micron model prints ERROR lines on any protocol/timing violation.
    errors = [l for l in output.splitlines() if " ERROR" in l]
    assert not errors, "Micron model reported errors:\n" + "\n".join(errors[:20])
    assert "MICRON_TB_PASS" in output, f"testbench did not pass:\n{output[-4000:]}"
