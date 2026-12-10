"""Calculate the maximum green strip centre range using the teacher camera model."""
import json
import math
from pathlib import Path
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'teacher/course/tools'))
import world_file as wf


def main():
    world = wf.load(str(HERE / 'worlds/full_correct.world'))
    goal = json.loads((HERE / 'geometry.json').read_text())['goal']
    patch = next(p for p in world.patches if p[0] == 'rect' and list(p[1:3]) == goal)
    rays = wf.rays(world)
    # sketch/run.py decimates the teacher's 640 × 480 RGB array at [1::2, 1::2].
    # mission_vision's wide STOP ROI uses x=8..311, y=20..219 of the result.
    cols = 2 * np.arange(8, 312) + 1
    rows = 2 * np.arange(20, 220) + 1
    # Apply loop.RollingCamera's sensor-to-scene sampling.
    sx = ((647 - cols) * wf.SCENE_W // wf.ARRAY_W)[None, :]
    sy = ((480 - rows) * wf.SCENE_H // wf.ARRAY_H)[:, None]
    t = rays['tfl'][sy, sx]
    forward = world.camera['fwd'] + t * rays['rf'][sy, sx]
    lateral = t * rays['rl'][sy, sx]
    distance = np.hypot(forward, lateral)
    i, j = np.unravel_index(np.argmax(distance), distance.shape)
    farthest = float(distance[i, j])
    half_diagonal = math.hypot(patch[3], patch[4]) / 2
    bound = farthest + half_diagonal
    print(json.dumps({
        'camera': world.camera, 'roi_xy_inclusive': [[8, 311], [20, 219]],
        'farthest_roi_pixel_xy': [int(j + 8), int(i + 20)],
        'farthest_ground_ray_m': farthest, 'ray_forward_m': float(forward[i, j]),
        'ray_lateral_m': float(lateral[i, j]), 'strip_length_width_m': list(patch[3:5]),
        'strip_half_diagonal_m': half_diagonal, 'strip_centre_visibility_bound_m': bound,
        'whole_mm_bound_m': math.ceil(bound * 1000) / 1000,
        'scope': 'This is a modeled geometric upper bound from any point of the strip entering the ROI.'
    }, indent=2))


if __name__ == '__main__':
    main()
