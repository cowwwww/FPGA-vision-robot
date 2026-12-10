"""Portable Verilator regression for bright-floor thresholds and chassis scaling."""
import os
from pathlib import Path
import subprocess
ROOT = Path(__file__).resolve().parents[2]
# MTRX_BUILD_DIR moves all build output (run_all_tests.sh uses /tmp when this folder is short of space).
OUT = Path(os.environ.get('MTRX_BUILD_DIR') or ROOT / 'build') / 'surface_checks'
OUT.mkdir(parents=True, exist_ok=True)
def build_jobs():
    """Parallel C++ compile jobs for Verilator --build.

    MTRX_JOBS overrides. Otherwise at most 4, and one per ~1.5 GB of memory
    available to this container (cgroup v2 or v1 limit, else MemAvailable):
    each g++ of a Verilator model can need over 1 GB, and the Ed workspace
    kills compilers that exceed its memory limit.
    """
    if os.environ.get("MTRX_JOBS"):
        return max(1, int(os.environ["MTRX_JOBS"]))
    jobs = min(os.cpu_count() or 1, 4)
    free = None
    for limit_file, usage_file in (("/sys/fs/cgroup/memory.max", "/sys/fs/cgroup/memory.current"),
                                   ("/sys/fs/cgroup/memory/memory.limit_in_bytes",
                                    "/sys/fs/cgroup/memory/memory.usage_in_bytes")):
        try:
            limit = open(limit_file).read().strip()
            if limit != "max" and int(limit) < 1 << 50:
                free = int(limit) - int(open(usage_file).read())
                break
        except (OSError, ValueError):
            pass
    if free is None:
        try:
            with open("/proc/meminfo") as f:
                free = next(int(l.split()[1]) * 1024 for l in f if l.startswith("MemAvailable:"))
        except (OSError, StopIteration, ValueError):
            pass
    if free is not None:
        jobs = min(jobs, max(1, free // (1536 << 20)))
    return jobs


JOBS = str(build_jobs())
print('Parallel compile jobs:', JOBS, flush=True)
import shutil
def run(args):
    subprocess.run([str(a) for a in args], cwd=ROOT, check=True)


def tidy(obj, keep):
    """Free disk space: keep only the built simulator in a Verilator build folder
    (the Ed workspace's disk is small; generated C++ and objects are not needed)."""
    for f in Path(obj).iterdir():
        if f.resolve() != Path(keep).resolve():
            shutil.rmtree(f) if f.is_dir() else f.unlink()

subprocess.run([__import__('sys').executable, str(ROOT / 'board/tools/check_pins.py')], check=True)

rtl = sorted((ROOT/'rtl').rglob('*.sv'))
board = sorted((ROOT/'board/rtl').glob('*.sv'))
vendor = [ROOT/'vendor/course_hwtest'/p for p in [
    'camera/rtl/video_pll.sv', 'camera/rtl/clock_divider.sv',
    'camera/rtl/ov7670_config.sv', 'camera/rtl/i2c_master.sv',
    'sonar/rtl/sonar_pll.sv', 'sonar/rtl/sonar_range.sv', 'ir/rtl/nec_decoder.sv','hwtest/rtl/hex_digit.sv']] + [ROOT / 'vendor/course_framegrab/rtl' / p for p in ['snapshot_ram.sv', 'snapshot_probes.sv']]

obj=OUT/'v27_key_start'
run(['verilator','--binary','--build','-j',JOBS,'--timing','--assert','-Wno-fatal','--top-module','test_v21_board_mode','--Mdir',obj,*rtl,*board,*vendor,ROOT/'board/tb/test_v21_board_mode.sv'])
run([obj/'Vtest_v21_board_mode'])
