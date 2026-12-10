"""Physical ground-strip layer for the sketch worlds.

The teacher renderer normally draws white tape above floor patches. Here the
user's coloured paper strips cover the tape, so world-space patch rays must win.
This changes only ray-rendered floor RGB; there is no direct RTL card injection.
"""
import math
import numpy as np
import world_file as wf

_teacher_floor = wf._floor

def floor_with_strips(w, x, y, d, balls):
    out = _teacher_floor(w, x, y, d, balls)
    # As in the teacher patch loop, the last declared visible patch wins.
    for p in w.patches:
        if p[0] == 'disc':
            _, px, py, radius, rgb = p
            mask = (x-px)**2 + (y-py)**2 <= radius**2
        else:
            _, px, py, length, width, heading, rgb = p
            c, s = math.cos(heading), math.sin(heading)
            u = (x-px)*c + (y-py)*s
            v = -(x-px)*s + (y-py)*c
            mask = (np.abs(u) <= length/2) & (np.abs(v) <= width/2)
        out[mask] = rgb
    return out

def install():
    wf._floor = floor_with_strips
