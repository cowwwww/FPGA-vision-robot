#!/usr/bin/env python3
"""V31 ordinary-corner pixel regression; keeps evidence outside build/ cleanup."""
from pathlib import Path
import os
import subprocess

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(os.environ.get('MTRX_CORNER_AUDIT_DIR', ROOT / 'validation_v31' / 'ordinary_rtl'))
OUT.mkdir(parents=True, exist_ok=True)
for name, top, source, test in (
    ('settled', 'v31_corner_top', 'v31_corner_top.sv', 'test_v31_corner.cpp'),
    ('legacy', 'v21_corner_top', 'v21_corner_top.sv', 'test_v21_corner.cpp'),
):
    obj = OUT / (name + '_obj')
    cmd = ['verilator', '--cc', '--exe', '--build', '-j', os.environ.get('MTRX_JOBS', '2'),
           '--assert', '-Wno-fatal', '--top-module', top, '--Mdir', str(obj),
           *map(str, sorted((ROOT / 'rtl').rglob('*.sv'))),
           str(ROOT / 'board/tb' / source), str(ROOT / 'board/tb' / test)]
    with (OUT / (name + '_build.log')).open('w') as log:
        subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
    result = subprocess.run([str(obj / ('V' + top))], capture_output=True, text=True)
    (OUT / (name + '_result.log')).write_text(result.stdout + result.stderr)
    print(result.stdout + result.stderr, end='', flush=True)
    result.check_returncode()
