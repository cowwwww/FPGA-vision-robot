"""Check the robot adaptor mapping against the teacher's pin table."""
from pathlib import Path
import csv
import re

ROOT = Path(__file__).resolve().parents[2]
expected = {r[0]: r[2] for r in csv.reader(
    (ROOT / 'board/pins/DE1-SoC-pinAssignments.csv').read_text().splitlines()) if len(r) >= 3}
qsf = (ROOT / 'board/quartus/robot_board.qsf').read_text()
locations = re.findall(r'^set_location_assignment (\S+) -to (\S+)$', qsf, re.M)
assert locations, 'No physical pin assignments'
for pin, signal in locations:
    assert expected.get(signal) == pin, f'Wrong pin for {signal}: {pin}'
assert len({signal for _, signal in locations if signal.startswith('GPIO_1[')}) == 36
for name in ('board/rtl/robot_board.sv', 'board/quartus/robot_board.sdc',
             'board/quartus/robot_board.qsf'):
    assert 'GPIO_0' not in (ROOT / name).read_text(), f'Wrong header in {name}'
print('PASS pins: GPIO_1 and all package locations match the teacher table')
