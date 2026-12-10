"""Check motion in the teacher simulator's path.csv."""
import csv
import json
import math
import sys
from pathlib import Path


def check_path(folder, mission):
    folder = Path(folder)
    with (folder / 'path.csv').open() as stream:
        rows = [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader(stream)]
    failures = []
    if not rows:
        print('FAIL: the simulator produced no path samples')
        return False
    first, last = rows[0], rows[-1]
    travel = sum(math.hypot(b['x_m'] - a['x_m'], b['y_m'] - a['y_m'])
                 for a, b in zip(rows, rows[1:]))
    if mission == 'straight':
        moving = [i for i, row in enumerate(rows)
                  if (row['v_left'] + row['v_right']) / 2 > 0.06]
        if not moving:
            failures.append('robot never reached 0.06 m/s')
        elif any((row['v_left'] + row['v_right']) / 2 < 0.05 for row in rows[moving[0]:]):
            failures.append('robot stopped or slowed below 0.05 m/s after starting')
        if last['x_m'] - first['x_m'] < 0.25:
            failures.append('robot did not travel 25 cm forwards')
        if max(abs(row['y_m'] - first['y_m']) for row in rows) > 0.08:
            failures.append('robot left the 8 cm line corridor')
    if mission == 'straight' and folder.name == 'v11_offset':
        if abs(first['y_m']) < 0.010 or abs(last['y_m']) >= abs(first['y_m']) / 2:
            failures.append('robot did not correct at least half the initial offset')
    if mission == 'no_line':
        if not any(int(row['probe']) == 3 for row in rows):
            failures.append('line loss was not observed')
        if any(abs(row[k]) > 0.001 for row in rows for k in ('v_left', 'v_right')):
            failures.append('a wheel moved without a line')
    log = (folder / 'sim.log').read_text()
    if not any(line.startswith('PASS:') for line in log.splitlines()):
        failures.append('the RTL mission checks did not pass')
    summary = {'mission': mission, 'passed': not failures,
               'duration_s': last['t_s'], 'travel_m': round(travel, 4),
               'final_x_m': last['x_m'], 'final_y_m': last['y_m'],
               'final_heading_deg': last['heading_deg'], 'failures': failures,
               'position_source': 'teacher simulator ground truth, not real robot odometry'}
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(('PASS' if not failures else 'FAIL') + f': {mission} path checks; travel {travel:.3f} m')
    for reason in failures:
        print('  ' + reason)
    return not failures


if __name__ == '__main__':
    sys.exit(0 if check_path(sys.argv[1], sys.argv[2]) else 1)
