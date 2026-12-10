"""Build and run the V21 physical-top routing and UART regression."""

import argparse
import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]


def run(out, jobs):
    rtl = sorted((ROOT / "rtl").rglob("*.sv"))
    board_rtl = sorted((ROOT / "board/rtl").glob("*.sv"))
    vendor = ROOT / "vendor/course_hwtest"
    framegrab = ROOT / "vendor/course_framegrab/rtl"
    peripherals = [vendor / path for path in (
        "camera/rtl/video_pll.sv", "camera/rtl/clock_divider.sv",
        "camera/rtl/ov7670_config.sv", "camera/rtl/i2c_master.sv",
        "ir/rtl/nec_decoder.sv", "hwtest/rtl/hex_digit.sv",
    )] + [framegrab / name for name in ("snapshot_ram.sv", "snapshot_probes.sv")]
    top = "test_v21_board_mode"
    subprocess.run([
        "verilator", "--binary", "--timing", "--assert", "-Wno-fatal",
        "--top-module", top, "-j", str(jobs), "--Mdir", out,
        *rtl, *board_rtl, *peripherals, ROOT / f"board/tb/{top}.sv",
    ], cwd=ROOT, check=True)
    subprocess.run([out / f"V{top}"], cwd=ROOT, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--jobs", type=int, default=int(os.environ.get("MTRX_JOBS", "2")))
    args = parser.parse_args()
    if args.out is None:
        with tempfile.TemporaryDirectory(prefix="v21_board_mode_") as directory:
            run(Path(directory), args.jobs)
    else:
        run(args.out.resolve(), args.jobs)
