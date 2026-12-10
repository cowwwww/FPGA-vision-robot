"""Physical colour/command boundary plus legacy fixture compatibility checks."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
ROOT = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get("V31_COLOUR_OUT", "/tmp/v31_astra_colour"))
OUT.mkdir(parents=True, exist_ok=True)
checks = (
    ("v31_colour_chain_top", "test_v31_colour_chain.cpp", ["marker_pixels.sv", "mission_vision.sv"], "v31_colour_chain_top.sv"),
    ("v25_colour_chain_top", "test_v25_colour_chain.cpp", ["marker_pixels.sv", "mission_vision.sv"], "v25_colour_chain_top.sv"),
    ("marker_pixels", "test_marker_pixels.cpp", ["marker_pixels.sv"], None),
)
sources = {ROOT / "board/tools/run_v31_colour_checks.py"}
for top, test, rtl, wrapper in checks:
    files = [ROOT / "board/rtl" / name for name in rtl]
    if wrapper:
        files.append(ROOT / "board/tb" / wrapper)
    files.append(ROOT / "board/tb" / test)
    sources.update(files)
    obj = OUT / top
    command = ["verilator", "--cc", "--exe", "--build", "-j", os.environ.get("MTRX_JOBS", "2"),
               "--assert", "-Wno-fatal", "--top-module", top, "--Mdir", str(obj), *map(str, files)]
    subprocess.run(command, cwd=ROOT, check=True)
    subprocess.run([str(obj / ("V" + top))], cwd=ROOT, check=True)
sources.add(ROOT / "board/tb/real_green_v26.hex")
sources.update((ROOT / "board/tb").glob("v31_*.hex"))
sources.add(ROOT / "board/tb/v31_capture_manifest.json")
(OUT / "source_hashes.json").write_text(json.dumps({str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(sources)}, indent=2)+"\n")
print("PASS V31 colour mapping, legacy stream compatibility, physical HSV/learning checks", flush=True)
