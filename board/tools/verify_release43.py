"""Record firmware43 release evidence after compilation and JTAG readback."""
import argparse
import hashlib
import json
import re
from pathlib import Path

args = argparse.ArgumentParser()
mode = args.add_mutually_exclusive_group()
mode.add_argument('--programmed-unverified', action='store_true', help='Configuration succeeded but version readback is unavailable')
mode.add_argument('--not-programmed', action='store_true', help='Verify build only; explicitly record cable-blocked programming')
options = args.parse_args()
root = Path(__file__).resolve().parents[2]
validation = root / 'validation_final'

def read(path):
    data = path.read_bytes()
    return data.decode('utf-16') if data[:2] in (b'\xff\xfe', b'\xfe\xff') else data.decode('utf-8-sig')

inputs = json.loads(read(validation / 'build_input_sha256.json'))
assert all(hashlib.sha256((root / p).read_bytes()).hexdigest() == v
           for p, v in inputs.items()), 'Build inputs changed'
tests = json.loads(read(validation / 'regression/result_summary.json'))
assert Path(tests['source']).resolve() == root
assert tests['all_passed'] and len(tests['tests']) == 17
assert all(v == 'PASS' for v in tests['tests'].values())
assert 'PASS compile and' in read(validation / 'build_console.log')
output = root / 'board/quartus/output_files'
slacks = [float(s) for s in re.findall(r'^Slack\s*:\s*(-?\d+(?:\.\d+)?)',
          read(output / 'robot_board.sta.summary'), re.M)]
assert slacks and min(slacks) >= 0
if not options.not_programmed:
    assert 'Configuration succeeded' in read(validation / 'program_final.log')
    if not options.programmed_unverified:
        readback = read(validation / 'program_readback.log')
        assert re.search(r'^firmware_version=43\s*$', readback, re.M)
        assert re.search(r'^LEDR3=1\s*$', readback, re.M)
        assert re.search(r'^LEDR5=0\s*$', readback, re.M)
sof = output / 'robot_board.sof'
digest = hashlib.sha256(sof.read_bytes()).hexdigest()
assert digest != '1d410dcfee6042f91cbaf327688d23802a7c33bbf8250e45132dd66e1eecede7'
patch = json.loads(read(root / 'validation_odom43/floor_patch_green/result.json'))
assert patch['passed']
baseline = json.loads(read(root / 'validation_odom43/baseline42_hashes.json'))
changed = [p for p,v in baseline.items() if hashlib.sha256((root/p).read_bytes()).hexdigest()!=v]
assert changed == ['board/rtl/robot_board.sv'], changed
result = dict(release='odom43', firmware_id=43,
              base_archive='MTRX3700_Group13_v39.zip',
              quartus_compile_passed=True, timing_checks=len(slacks),
              minimum_slack_ns=min(slacks), native_tests_passed=17,
              native_all_passed=True, odometry_patch_test_passed=True, total_native_tests_passed=18, changed_rtl=changed, sources_unchanged_during_build=True,
              source_config_files_checked=len(inputs), sof_sha256=digest,
              hardware_tested=False, programming_verified=None if options.not_programmed or options.programmed_unverified else 43,
              programming_status='not programmed: USB-Blaster absent' if options.not_programmed else ('JTAG configuration succeeded; USB disconnected before version readback' if options.programmed_unverified else 'JTAG configured and read back43'),
              stopped_after_programming=None if options.not_programmed or options.programmed_unverified else True,
              verilator_full_suite='not completed: Verilator unavailable',
              distance_scale_mm_per_pixel=1.94,
              distance_calibration='unchanged194/100; x80 floor patch instead of x160 tape. Physical40cm recheck pending')
(validation / 'release_result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
(validation / 'SOF_SHA256.txt').write_text(digest + '  board/quartus/output_files/robot_board.sof\n', encoding='ascii')
print(json.dumps(result, indent=2))
