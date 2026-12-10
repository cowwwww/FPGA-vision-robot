"""Windows-native replica of board/tools/run_surface_checks.py (Verilator via zig c++).
Usage: python win_surface_checks.py <project_root> <deps_dir>
Development run only; not R6 certification."""
import subprocess, sys, os
from pathlib import Path

ROOT = Path(sys.argv[1]).resolve()
DEPS = Path(sys.argv[2]).resolve()
VR = DEPS / 'verilator'
VB = VR / 'bin/verilator_bin.exe'
ZIG = DEPS / 'ziglang/zig.exe'
OUT = ROOT / 'build/surface_checks_win'
OUT.mkdir(parents=True, exist_ok=True)
env = os.environ.copy()
env['VERILATOR_ROOT'] = VR.as_posix()
env['ZIG_GLOBAL_CACHE_DIR'] = str(OUT / 'zig_global')
env['ZIG_LOCAL_CACHE_DIR'] = str(OUT / 'zig_local')
# Keep compiler intermediates in the writable build tree. The Windows sandbox
# redirected TEMP can reject Zig's rename of assembly temporary files.
temp_dir = OUT / 'tmp'
temp_dir.mkdir(exist_ok=True)
env['TEMP'] = env['TMP'] = str(temp_dir)


def run(args, log=None):
    r = subprocess.run([str(a) for a in args], cwd=ROOT, env=env, capture_output=True, text=True)
    text = r.stdout + r.stderr
    if log:
        (OUT / log).write_text(text, encoding='utf-8')
    if r.returncode:
        print(text[-4000:])
        raise SystemExit(f'FAILED: {args[0]} ({log})')
    return r.stdout


def build(label, top, sources, bench, params=(), defines=(), run_now=True):
    obj = OUT / label
    obj.mkdir(exist_ok=True)
    run([VB, '--cc', '--assert', '--top-module', top, '--Mdir', obj, *params, *sources], f'{label}_verilate.log')
    exe = obj / f'{label}.exe'
    run([ZIG, 'c++', '-std=c++17', '-O1', '-DVL_TIME_CONTEXT', *defines, '-I' + str(obj), '-I' + str(VR / 'include'),
         '-I' + str(VR / 'include/vltstd'), *sorted(obj.glob('*.cpp')), VR / 'include/verilated.cpp',
         VR / 'include/verilated_threads.cpp', bench, '-o', exe], f'{label}_link.log')
    if not run_now:
        return exe
    out = run([exe], f'{label}_run.log')
    print(f'[{label}]', out.strip())
    return exe


subprocess.run([__import__('sys').executable, str(ROOT / 'board/tools/check_pins.py')], check=True)

rtl = sorted((ROOT / 'rtl').rglob('*.sv'))
board = sorted((ROOT / 'board/rtl').glob('*.sv'))
vendor = [ROOT / 'vendor/course_hwtest' / p for p in [
    'camera/rtl/video_pll.sv', 'camera/rtl/clock_divider.sv', 'camera/rtl/ov7670_config.sv',
    'camera/rtl/i2c_master.sv', 'sonar/rtl/sonar_pll.sv', 'sonar/rtl/sonar_range.sv', 'ir/rtl/nec_decoder.sv','hwtest/rtl/hex_digit.sv']] + [ROOT / 'vendor/course_framegrab/rtl' / p for p in ['snapshot_ram.sv', 'snapshot_probes.sv']]
run([VB, '--lint-only', '--timing', '-Wno-fatal', '--top-module', 'robot_board', *rtl, *board, *vendor], 'board_lint.log')
print('[lint] robot_board lint completed (warnings in board_lint.log)')
for cap in (100, 200):
    build(f'adapters_{cap}', 'board_adapters_top', [*rtl, *board, ROOT / 'board/tb/board_adapters_top.sv'],
          ROOT / 'board/tb/test_board.cpp', [f'-GMAX_MMPS={cap}'], [f'-DTEST_MAX_MMPS={cap}'])
build('white_line', 'line_detector', [ROOT / 'rtl/vision/line_detector.sv', ROOT / 'rtl/vision/hdiff.sv',
      ROOT / 'rtl/common/unsigned_divider.sv'], ROOT / 'board/tb/test_white_line.cpp')
build('robust_line', 'robust_line_top', [*rtl, ROOT / 'board/tb/robust_line_top.sv'], ROOT / 'board/tb/test_robust_line.cpp')
build('robust_hold', 'robust_line_top', [*rtl, ROOT / 'board/tb/robust_line_top.sv'],
      ROOT / 'board/tb/test_robust_hold.cpp', ['-GHOLD_FRAMES=2'])
build('sonar', 'sonar_chain_top', [ROOT / 'vendor/course_hwtest/sonar/rtl/sonar_range.sv',
      ROOT / 'rtl/navigation/distance_guard.sv', ROOT / 'board/rtl/sonar_status.sv',
      ROOT / 'board/tb/sonar_chain_top.sv'], ROOT / 'board/tb/test_sonar_chain.cpp', ['-Wno-fatal'])
build('continuity', 'navigation_fsm', [ROOT / 'rtl/navigation/navigation_fsm.sv'], ROOT / 'board/tb/test_continuity.cpp',
      ['-GHOLD_FRAMES=2', '-GHOLD_CYCLES=100', '-GFRAME_TIMEOUT=200', '-GBASE_SPEED=154'])
build('distance', 'command_distance', [ROOT / 'board/rtl/command_distance.sv'], ROOT / 'board/tb/test_command_distance.cpp',
      ['-GCLKS_PER_MS=2'])
build('mission_vision', 'mission_vision', [ROOT/'board/rtl/fork_path45.sv',ROOT/'board/rtl/mission_vision.sv'], ROOT/'board/tb/test_mission_vision.cpp')
# V6 R7 frame grab: camera bytes -> capture -> detector -> frame_snap_qvga -> dump.bin,
# decoded by the course tools/grab.py, checked by the golden model, then replayed
# through the RTL from frame.hex and the board's adaptive state.
FG = ROOT / 'vendor/course_framegrab'
chain = build('snap_chain', 'snap_chain_top',
              [*rtl, ROOT / 'board/rtl/camera_to_qvga.sv', ROOT / 'board/rtl/frame_snap_qvga.sv',
               FG / 'rtl/snapshot_ram.sv', FG / 'rtl/snapshot_probes.sv', ROOT / 'board/tb/snap_chain_top.sv'],
              ROOT / 'board/tb/test_snap_chain.cpp', ['--public-flat-rw', '-Wno-fatal'], run_now=False)
# Same detector configuration as robot_board (robust path present).
replay = build('snap_replay', 'robot_core', rtl, ROOT / 'board/tb/test_snap_replay.cpp',
               ['--public-flat-rw', '-Wno-fatal', '-GROBUST_LINE=1'], run_now=False)
grabs = []
for scenario in ('auto', 'bypass', 'manual', 'dark', 'flat'):
    grab = OUT / f'grab_{scenario}'
    grab.mkdir(exist_ok=True)
    print('[snap_chain]', run([chain, scenario, grab], f'snap_chain_{scenario}.log').strip())
    print('[decode]', run([sys.executable, ROOT / 'tools/framegrab_golden.py', '--decode', grab / 'dump.bin',
                           '--out', grab], f'decode_{scenario}.log').strip())
    print('[snap_replay]', run([replay, grab], f'snap_replay_{scenario}.log').strip())
    grabs.append(grab)
print('[golden]', run([sys.executable, ROOT / 'tools/framegrab_golden.py', *grabs, '--json', OUT / 'golden_summary.json'],
                      'golden.log').strip())
# Negative check: a grab whose count field is off by one must be caught by both.
import json, shutil
bad = OUT / 'grab_auto_corrupted'
shutil.copytree(OUT / 'grab_auto', bad, dirs_exist_ok=True)
res = json.loads((bad / 'results.json').read_text())
res['results'][2] ^= 1 << 14                                  # far-row count, least significant bit
(bad / 'results.json').write_text(json.dumps(res))
for label, cmd in (('golden', [sys.executable, ROOT / 'tools/framegrab_golden.py', bad]), ('snap_replay', [replay, bad])):
    r = subprocess.run([str(c) for c in cmd], cwd=ROOT, env=env, capture_output=True, text=True)
    if r.returncode == 0:
        raise SystemExit(f'FAILED: {label} did not detect the corrupted grab')
    print(f'[{label}] CAUGHT corrupted grab (far-row count changed by one)')
print('SURFACE CHECKS PASSED (Windows development run)')
