"""Check both bends against simulator ground truth; no wheel-route reconstruction."""
import json
import re
import numpy as np

def check_follow(world, folder, rows):
    points = re.search(r'points_m=([^ ]+)', world.read_text())[1]
    track = np.array([list(map(float, pair.split(','))) for pair in points.split(';')])
    path = np.array([[row['x_m'], row['y_m']] for row in rows])
    segments = np.diff(track, axis=0)
    offset = path[:, None, :] - track[:-1]
    fraction = np.clip((offset * segments).sum(axis=2) / (segments**2).sum(axis=1), 0, 1)
    error = np.linalg.norm(offset - fraction[:, :, None] * segments, axis=2).min(axis=1)
    straight = (path[:, 0] > .16) & (path[:, 0] < .22)
    after_step = (path[:, 0] > .58) & (path[:, 0] < .65)
    settled = abs(path[after_step, 1] - track[2, 1])
    failures = []
    if not straight.any() or error[straight].max() > .005:
        failures.append('did not correct the starting offset before the bend')
    if not settled.size or settled.max() > .005:
        failures.append('did not recenter after the 12 mm step while driving')
    if path[-1, 0] < track[-2, 0] + .15 or abs(path[-1, 1] - track[-1, 1]) > .02 or error.max() > .03:
        failures.append('did not follow both bends to the exit straight')
    metrics = dict(initial_mm=error[0]*1000,
                   corrected_mm=error[straight].max()*1000 if straight.any() else None,
                   after_step_mm=settled.max()*1000 if settled.size else None,
                   max_track_error_mm=error.max()*1000, end_m=path[-1].tolist(), failures=failures)
    (folder / 'follow.json').write_text(json.dumps(metrics, indent=2))
    return failures
