#!/usr/bin/env python3
"""Standalone CLI runner for the Rev 28 X2D Closed-Loop Virtual Focus Simulator."""
import subprocess
import tempfile
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent
AFC_DIR = SIM_DIR.parent


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="x2d_afc_sim_") as td:
        bin_path = Path(td) / "test_afc_sim"
        cmd = [
            "gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror",
            "-I", str(AFC_DIR), "-I", str(SIM_DIR),
            str(SIM_DIR / "test_afc_sim.c"), "-lm", "-o", str(bin_path),
        ]
        subprocess.run(cmd, check=True)
        res = subprocess.run([str(bin_path)], check=True, text=True, capture_output=True)
        print(res.stdout, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
