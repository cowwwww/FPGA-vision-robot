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
run(['verilator', '--lint-only', '--timing', '-Wno-fatal', '--top-module', 'robot_board', *rtl, *board, *vendor])
for cap in (100, 200):
    obj = OUT/f'adapters_{cap}'
    run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
         '--top-module', 'board_adapters_top', '--Mdir', obj,
         f'-GMAX_MMPS={cap}', '-CFLAGS', f'-DTEST_MAX_MMPS={cap}',
         *rtl, *board, ROOT/'board/tb/board_adapters_top.sv', ROOT/'board/tb/test_board.cpp'])
    tidy(obj, obj/'Vboard_adapters_top')
    run([obj/'Vboard_adapters_top'])
obj = OUT/'sonar'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert', '-Wno-fatal',
     '--top-module', 'sonar_chain_top', '--Mdir', obj,
     ROOT/'vendor/course_hwtest/sonar/rtl/sonar_range.sv', ROOT/'rtl/navigation/distance_guard.sv',
     ROOT/'board/rtl/sonar_status.sv', ROOT/'board/tb/sonar_chain_top.sv', ROOT/'board/tb/test_sonar_chain.cpp'])
tidy(obj, obj/'Vsonar_chain_top')
run([obj/'Vsonar_chain_top'])
obj = OUT/'marker_pixels'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','marker_pixels',
     '--Mdir',obj,ROOT/'board/rtl/marker_pixels.sv',ROOT/'board/tb/test_marker_pixels.cpp'])
run([obj/'Vmarker_pixels'])
obj = OUT/'white_line'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'line_detector', '--Mdir', obj,
     ROOT/'rtl/vision/line_detector.sv', ROOT/'rtl/vision/hdiff.sv', ROOT/'rtl/common/unsigned_divider.sv',
     ROOT/'board/tb/test_white_line.cpp'])
tidy(obj, obj/'Vline_detector')
run([obj/'Vline_detector'])
obj = OUT/'robust_line'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'robust_line_top', '--Mdir', obj, *rtl,
     ROOT/'board/tb/robust_line_top.sv', ROOT/'board/tb/test_robust_line.cpp'])
tidy(obj, obj/'Vrobust_line_top')
run([obj/'Vrobust_line_top'])

obj = OUT/'robust_hold'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'robust_line_top', '--Mdir', obj, '-GHOLD_FRAMES=2', *rtl,
     ROOT/'board/tb/robust_line_top.sv', ROOT/'board/tb/test_robust_hold.cpp'])
tidy(obj, obj/'Vrobust_line_top')
run([obj/'Vrobust_line_top'])

obj = OUT/'continuity'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'navigation_fsm', '--Mdir', obj,
     '-GHOLD_FRAMES=2', '-GHOLD_CYCLES=100', '-GFRAME_TIMEOUT=200', '-GBASE_SPEED=154',
     ROOT/'rtl/navigation/navigation_fsm.sv', ROOT/'board/tb/test_continuity.cpp'])
tidy(obj, obj/'Vnavigation_fsm')
run([obj/'Vnavigation_fsm'])
obj = OUT/'distance'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'command_distance', '--Mdir', obj, '-GCLKS_PER_MS=2',
     ROOT/'board/rtl/command_distance.sv', ROOT/'board/tb/test_command_distance.cpp'])
tidy(obj, obj/'Vcommand_distance')
run([obj/'Vcommand_distance'])

# Current mission camera; obsolete autonomous exploration and route logging removed.
obj = OUT/'mission_vision'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert',
     '--top-module', 'mission_vision', '--Mdir', obj,
     ROOT/'board/rtl/branch_arm_tracker.sv',ROOT/'board/rtl/fork_path45.sv',ROOT/'board/rtl/mission_vision.sv', ROOT/'board/tb/test_mission_vision.cpp'])
tidy(obj, obj/'Vmission_vision')
run([obj/'Vmission_vision'])

# V6 R7 frame grab (same steps as run_surface_checks_win.py): capture chain ->
# dump.bin -> course grab.py -> golden model -> RTL replay, plus a corrupted grab
# that both checks must reject.
import json, shutil, sys
FG = ROOT/'vendor/course_framegrab'
obj = OUT/'snap_chain'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert', '--public-flat-rw', '-Wno-fatal',
     '--top-module', 'snap_chain_top', '--Mdir', obj, *rtl, ROOT/'board/rtl/camera_to_qvga.sv',
     ROOT/'board/rtl/frame_snap_qvga.sv', FG/'rtl/snapshot_ram.sv', FG/'rtl/snapshot_probes.sv',
     ROOT/'board/tb/snap_chain_top.sv', ROOT/'board/tb/test_snap_chain.cpp'])
chain = obj/'Vsnap_chain_top'
tidy(obj, chain)
obj = OUT/'snap_replay'
run(['verilator', '--cc', '--exe', '--build', '-j', JOBS, '--assert', '--public-flat-rw', '-Wno-fatal',
     '-GROBUST_LINE=1', '--top-module', 'robot_core', '--Mdir', obj, *rtl, ROOT/'board/tb/test_snap_replay.cpp'])
replay = obj/'Vrobot_core'
tidy(obj, replay)
grabs = []
for scenario in ('auto', 'bypass', 'manual', 'dark', 'flat'):
    grab = OUT/f'grab_{scenario}'
    grab.mkdir(exist_ok=True)
    run([chain, scenario, grab])
    run([sys.executable, ROOT/'tools/framegrab_golden.py', '--decode', grab/'dump.bin', '--out', grab])
    run([replay, grab])
    grabs.append(grab)
run([sys.executable, ROOT/'tools/framegrab_golden.py', *grabs, '--json', OUT/'golden_summary.json'])
bad = OUT/'grab_auto_corrupted'
shutil.copytree(OUT/'grab_auto', bad, dirs_exist_ok=True)
res = json.loads((bad/'results.json').read_text())
res['results'][2] ^= 1 << 14
(bad/'results.json').write_text(json.dumps(res))
for cmd in ([sys.executable, ROOT/'tools/framegrab_golden.py', bad], [replay, bad]):
    if subprocess.run([str(c) for c in cmd], cwd=ROOT).returncode == 0:
        raise SystemExit('FAILED: corrupted grab not detected')
    print('CAUGHT corrupted grab')

# V11 full-pixel follow-mode checks using the same core parameter as the board.
obj=OUT/'v11_follow'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert',
     '--top-module','robust_line_top','--Mdir',obj,'-GFOLLOW_PROFILE=1',
     *rtl, ROOT/'board/tb/robust_line_top.sv',ROOT/'board/tb/test_v11_follow.cpp'])
run([obj/'Vrobust_line_top'])

obj=OUT/'v14_follow'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert',
     '--top-module','robust_line_top','--Mdir',obj,'-GFOLLOW_PROFILE=3',
     *rtl, ROOT/'board/tb/robust_line_top.sv',ROOT/'board/tb/test_v14_follow.cpp'])
run([obj/'Vrobust_line_top'])

obj=OUT/'v14_card_start'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert',
     '--top-module','card_maze','--Mdir',obj,
     ROOT/'board/rtl/explorer.sv', ROOT/'board/tb/test_v14_card_start.cpp'])
run([obj/'Vcard_maze'])

for name,top,params,files in (
 ('v16_measure','motion_measurement',[],[ROOT/'rtl/vision/motion_result.sv']),
 ('v16_cards','card_maze',['-GPREPLACED=1','-GCLKS_PER_MS=1'],[ROOT/'board/rtl/explorer.sv'])):
 obj=OUT/name
 run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module',top,'--Mdir',obj,*params,*files,ROOT/f'board/tb/test_{name}.cpp'])
 run([obj/f'V{top}'])

obj=OUT/'v16_loaded_transport'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','board_adapters_top','--Mdir',obj,
 '-GMAX_MMPS=200','-GPWM_LOAD_BOOST=8','-GMIN_RUN_PWM=32','-CFLAGS','-DTEST_MAX_MMPS=200 -DTEST_BOOST=8 -DTEST_MIN_PWM=32',
 *rtl,*board,ROOT/'board/tb/board_adapters_top.sv',ROOT/'board/tb/test_board.cpp'])
run([obj/'Vboard_adapters_top'])

obj=OUT/'v16_side_cards'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','direction_card','--Mdir',obj,
 '-GWIDE_ROI=1',ROOT/'board/rtl/branch_arm_tracker.sv',ROOT/'board/rtl/fork_path45.sv',ROOT/'board/rtl/mission_vision.sv',ROOT/'board/tb/test_v16_side_cards.cpp'])
run([obj/'Vdirection_card'])

obj=OUT/'v17_align'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','robust_line_top','--Mdir',obj,
 '-GFOLLOW_PROFILE=4',*rtl,ROOT/'board/tb/robust_line_top.sv',ROOT/'board/tb/test_v17_align.cpp'])
run([obj/'Vrobust_line_top'])

obj=OUT/'v18_vertical'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','robust_line_top','--Mdir',obj,
 '-GFOLLOW_PROFILE=5',*rtl,ROOT/'board/tb/robust_line_top.sv',ROOT/'board/tb/test_v18_vertical.cpp'])
run([obj/'Vrobust_line_top'])

obj=OUT/'v19_power'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','board_adapters_top','--Mdir',obj,
 '-GMAX_MMPS=200','-GPWM_LOAD_BOOST=18','-GMIN_RUN_PWM=40','-GMAX_PWM=65','-CFLAGS','-DTEST_MAX_MMPS=200 -DTEST_BOOST=18 -DTEST_MIN_PWM=40 -DTEST_MAX_PWM=65',
 *rtl,*board,ROOT/'board/tb/board_adapters_top.sv',ROOT/'board/tb/test_board.cpp'])
run([obj/'Vboard_adapters_top'])
obj=OUT/'v19_junction'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','card_maze','--Mdir',obj,
 '-GPREPLACED=1','-GCLKS_PER_MS=1','-GAXLE_ADVANCE_MS=490',ROOT/'board/rtl/explorer.sv',ROOT/'board/tb/test_v16_cards.cpp'])
run([obj/'Vcard_maze'])

obj=OUT/'v19_motion_range'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','camera_motion','--Mdir',obj,
 '-GR=11',*rtl,ROOT/'board/tb/test_v19_motion_range.cpp'])
run([obj/'Vcamera_motion'])

obj=OUT/'v19_mm'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','image_distance_display','--Mdir',obj,
 ROOT/'board/rtl/image_distance_display.sv',ROOT/'board/tb/test_image_distance_display.cpp'])
run([obj/'Vimage_distance_display'])

obj=OUT/'v20_power'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','board_adapters_top','--Mdir',obj,
 '-GMAX_MMPS=200','-GPWM_LOAD_BOOST=28','-GMIN_RUN_PWM=50','-GMAX_PWM=90','-GMIN_TURN_PWM=85','-CFLAGS','-DTEST_MAX_MMPS=200 -DTEST_BOOST=28 -DTEST_MIN_PWM=50 -DTEST_MAX_PWM=90 -DTEST_TURN_PWM=85',
 *rtl,*board,ROOT/'board/tb/board_adapters_top.sv',ROOT/'board/tb/test_board.cpp'])
run([obj/'Vboard_adapters_top'])

obj=OUT/'v20_corner'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','robust_line_top','--Mdir',obj,
 '-GFOLLOW_PROFILE=6',*rtl,ROOT/'board/tb/v20_corner_top.sv',ROOT/'board/tb/test_v20_corner.cpp'])
run([obj/'Vrobust_line_top'])

obj=OUT/'v21_linear_power'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','board_adapters_top','--Mdir',obj,
 '-GMAX_MMPS=200','-GLINEAR_FROM_MIN=1','-GMIN_RUN_PWM=56','-GMAX_PWM=90','-GMIN_TURN_PWM=85','-CFLAGS','-DTEST_MAX_MMPS=200 -DTEST_LINEAR=1 -DTEST_MIN_PWM=56 -DTEST_MAX_PWM=90 -DTEST_TURN_PWM=85',
 *rtl,*board,ROOT/'board/tb/board_adapters_top.sv',ROOT/'board/tb/test_board.cpp'])
run([obj/'Vboard_adapters_top'])
obj=OUT/'v21_start'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module','board_adapters_top','--Mdir',obj,
 '-GMAX_MMPS=200','-GLINEAR_FROM_MIN=1','-GMIN_RUN_PWM=56','-GMAX_PWM=90','-GMIN_TURN_PWM=85','-GSTART_PWM=75','-GSTART_PACKETS=6',
 *rtl,*board,ROOT/'board/tb/board_adapters_top.sv',ROOT/'board/tb/test_v21_start.cpp'])
run([obj/'Vboard_adapters_top'])

obj=OUT/'v21_corner'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','-CFLAGS','-std=c++17','--top-module','v21_corner_top','--Mdir',obj,
 '-GFOLLOW_PROFILE=6',*rtl,ROOT/'board/tb/v21_corner_top.sv',ROOT/'board/tb/test_v21_corner.cpp'])
run([obj/'Vv21_corner_top'])

run([sys.executable, ROOT/'board/tools/run_board_mode.py', '--jobs', JOBS, '--out', OUT/'v21_board_mode'])

# V25 printed-card and junction-before-card regressions.
for name, top, params, files in (
 ('v25_direction_card','direction_card',['-GWIDE_ROI=1'],[ROOT/'board/rtl/branch_arm_tracker.sv',ROOT/'board/rtl/fork_path45.sv',ROOT/'board/rtl/mission_vision.sv']),
 ('v25_junction_wait','card_maze',['-GPREPLACED=1','-GCLKS_PER_MS=1'],[ROOT/'board/rtl/explorer.sv'])):
 obj=OUT/name
 run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','--top-module',top,'--Mdir',obj,*params,*files,ROOT/f'board/tb/test_{name}.cpp'])
 run([obj/f'V{top}'])

obj=OUT/'v25_colour_chain'
run(['verilator','--cc','--exe','--build','-j',JOBS,'--assert','-Wno-fatal',
 '--top-module','v25_colour_chain_top','--Mdir',obj,
 ROOT/'board/rtl/marker_pixels.sv',ROOT/'board/rtl/branch_arm_tracker.sv',ROOT/'board/rtl/fork_path45.sv',ROOT/'board/rtl/mission_vision.sv',
 ROOT/'board/tb/v25_colour_chain_top.sv',ROOT/'board/tb/test_v25_colour_chain.cpp'])
run([obj/'Vv25_colour_chain_top'])

# V26 neutral-paper calibration and anchored tape-width strip regression.
for name,files in (
 ('wb_calibration',[ROOT/'vendor/course_hwtest/camera/rtl/ov7670_config.sv',ROOT/'vendor/course_hwtest/camera/rtl/i2c_master.sv']),
 ('v26_strip',[ROOT/'board/rtl/marker_pixels.sv'])):
 obj=OUT/name
 run(['verilator','--binary','--timing','--assert','-Wno-fatal','--top-module','test_'+name,'--Mdir',obj,*files,ROOT/('board/tb/test_'+name+'.sv')])
 run([obj/('Vtest_'+name)])
