"""Replay real Y-fork/mirror and legacy topology negatives through actual RTL."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
ROOT = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get("V31_FORK_OUT", "/tmp/v31_astra_colour"))
OUT.mkdir(parents=True, exist_ok=True)
sources = {Path(__file__).resolve(), ROOT / "board/rtl/mission_vision.sv",
           ROOT / "board/tb/v31_blue_floor.hex", ROOT / "board/tb/v28_ground_gray.bin",
           ROOT / "board/tb/v29_junction_gray.bin"}
for name in ("v31_fork", "mission_vision"):
    test = ROOT / f"board/tb/test_{name}.cpp"
    sources.add(test)
    obj = OUT / name
    subprocess.run(["verilator", "--cc", "--exe", "--build", "-j", os.environ.get("MTRX_JOBS", "2"),
                    "--assert", "-Wno-fatal", "--top-module", "mission_vision", "--Mdir", str(obj),
                    str(ROOT / "board/rtl/fork_path45.sv"),str(ROOT / "board/rtl/mission_vision.sv"), str(test)], cwd=ROOT, check=True)
    subprocess.run([str(obj / "Vmission_vision")], cwd=ROOT, check=True)
(OUT / "fork_source_hashes.json").write_text(json.dumps({str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(sources)}, indent=2)+"\n")
print("PASS V31 actual-photo Y topology and legacy mission checks", flush=True)
