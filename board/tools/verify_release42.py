"""Record firmware42 release evidence after compilation and JTAG readback."""
import hashlib
import json
import re
from pathlib import Path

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
assert 'Configuration succeeded' in read(validation / 'program_final.log')
readback = read(validation / 'program_readback.log')
assert re.search(r'^firmware_version=42\s*$', readback, re.M)
assert re.search(r'^LEDR3=1\s*$', readback, re.M)
assert re.search(r'^LEDR5=0\s*$', readback, re.M)
sof = output / 'robot_board.sof'
digest = hashlib.sha256(sof.read_bytes()).hexdigest()
assert digest != 'df25f085f9f4a05f5e6c3e1f0553776768af7e03214552a73c88b721ef1a3d22'
result = dict(release='final_fix', firmware_id=42,
              base_archive='MTRX3700_Group13_v39.zip',
              quartus_compile_passed=True, timing_checks=len(slacks),
              minimum_slack_ns=min(slacks), native_tests_passed=17,
              native_all_passed=True, sources_unchanged_during_build=True,
              source_config_files_checked=len(inputs), sof_sha256=digest,
              hardware_tested=False, programming_verified=42,
              stopped_after_programming=True,
              verilator_full_suite='not completed: Verilator unavailable',
              distance_scale_mm_per_pixel=1.94,
              distance_calibration='approximate net accepted image Y displacement; half firmware41')
(validation / 'release_result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
(validation / 'SOF_SHA256.txt').write_text(digest + '  board/quartus/output_files/robot_board.sof\n', encoding='ascii')
print(json.dumps(result, indent=2))
