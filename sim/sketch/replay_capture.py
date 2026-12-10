"""Replay saved RGB565 pixels through the sketch RTL bridge without a chassis."""
import argparse
import ctypes
import hashlib
import itertools
import json
from pathlib import Path

import numpy as np


def load_capture(path, mirror):
    capture_bytes = path.read_bytes()
    pixels = np.array([int(word, 16) for word in capture_bytes.split()], dtype=np.uint16)
    input_size = {19200: (120, 160), 76800: (240, 320)}.get(len(pixels))
    if input_size is None:
        raise ValueError(f'{path} must contain 160x120 or 320x240 RGB565 hex words')
    pixels = pixels.reshape(input_size)
    if input_size == (120, 160):
        pixels = pixels.repeat(2, axis=0).repeat(2, axis=1)
    if mirror:
        pixels = pixels[:, ::-1]
    return np.ascontiguousarray(pixels), hashlib.sha256(capture_bytes).hexdigest(), input_size


def replay(library, images):
    lib = ctypes.CDLL(str(library.resolve()))
    lib.create_robot.restype = ctypes.c_void_p
    lib.delete_robot.argtypes = [ctypes.c_void_p]
    lib.step_robot.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint16),
                               ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
    fields = ('left_pwm', 'right_pwm', 'state', 'choice', 'visits', 'stopped',
              'rows', 'branches', 'centres_packed', 'nav', 'card', 'pending',
              'options', 'near', 'good', 'inhibit', 'fault', 'stop_seen', 'corner_debug')
    values = (ctypes.c_int * len(fields))()
    robot = lib.create_robot()
    try:
        for index, pixels in enumerate(images):
            ptr = pixels.ctypes.data_as(ctypes.POINTER(ctypes.c_uint16))
            lib.step_robot(robot, ptr, 4000, values)
            row = dict(zip(fields, map(int, values)))
            row['frame'] = index + 1
            row['centres'] = [(row['centres_packed'] >> (9 * i)) & 511 for i in range(3)]
            yield row
    finally:
        lib.delete_robot(robot)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--frames', type=int, default=12)
    parser.add_argument('--mirror', action='store_true')
    parser.add_argument('--warmup', type=Path, help='replay this straight-tape capture first')
    parser.add_argument('--expect-both', action='store_true')
    parser.add_argument('--expect-card', type=int, choices=(1, 4),
                        help='expect this direction and no stop in the tested capture')
    parser.add_argument('--expect-approach', type=int, choices=(1, 4),
                        help='expect this direction after a straight-tape warmup')
    parser.add_argument('--expect-stop', action='store_true',
                        help='expect a latched green stop and zero PWM from the next camera sample')
    args = parser.parse_args()
    if args.frames < 3:
        parser.error('--frames must be at least 3')
    if args.expect_approach and not args.warmup:
        parser.error('--expect-approach requires --warmup')
    pixels, capture_hash, input_size = load_capture(args.capture, args.mirror)
    images = itertools.repeat(pixels, args.frames)
    warmup_hash = None
    if args.warmup:
        warmup, warmup_hash, _ = load_capture(args.warmup, args.mirror)
        images = itertools.chain(itertools.repeat(warmup, args.frames), images)
    rows = list(replay(args.library, images))
    errors = []
    observed = rows[args.frames:] if args.warmup else rows
    if args.expect_both and not all((row['branches'] & 5) == 5 for row in rows[-3:]):
        errors.append('missing left or right exit in the final three frames')
    if args.expect_card:
        if not all(row['card'] == args.expect_card for row in observed[-3:]):
            errors.append('expected direction was absent from one of the final three frames')
        if any(row['stop_seen'] or row['fault'] for row in observed):
            errors.append('direction capture caused a false stop or fault')
    if args.expect_approach:
        warm_rows = rows[:args.frames]
        if any(row['branches'] or row['card'] or row['visits'] or row['stop_seen'] for row in warm_rows):
            errors.append('straight-tape capture produced a false junction, card or stop')
        if not any(row['state'] == 2 and row['choice'] == args.expect_approach and row['visits'] == 1
                   for row in rows[args.frames:]):
            errors.append('junction capture did not trigger the expected approach')
        if any(row['fault'] for row in rows[4:]):
            errors.append('mission fault during replay')
    if args.expect_stop:
        detection = next((i for i, row in enumerate(observed) if row['stop_seen']), None)
        if detection is None or detection == len(observed) - 1:
            errors.append('no green stop with time left to verify its latch')
        else:
            if not observed[detection]['stopped'] or not observed[detection]['inhibit']:
                errors.append('first green stop did not immediately latch and inhibit motion')
            if any(not row['stopped'] or row['left_pwm'] or row['right_pwm']
                   for row in observed[detection + 1:]):
                errors.append('stop or zero PWM was lost after green detection')
        if any(row['state'] == 3 or row['fault'] for row in observed):
            errors.append('turn or fault during green stop replay')
        if args.warmup:
            warm_rows = rows[:args.frames]
            before = warm_rows[-1]
            if any(row['stop_seen'] for row in warm_rows):
                errors.append('green stop was already latched during straight-tape warmup')
            if before['state'] != 1 or not (before['left_pwm'] or before['right_pwm']):
                errors.append('straight-tape warmup did not end in moving follow')
    print(json.dumps({
        'capture_sha256': capture_hash,
        'warmup_sha256': warmup_hash,
        'warmup_frames': args.frames if args.warmup else 0,
        'library_sha256': hashlib.sha256(args.library.read_bytes()).hexdigest(),
        'capture_input_size': list(reversed(input_size)), 'mirrored': args.mirror,
        'scope': 'Repeated static camera pixels, optionally after a straight-tape capture. No simulated chassis motion.',
        'failures': errors,
        'frames': rows,
    }, indent=2))
    return bool(errors)


if __name__ == '__main__':
    raise SystemExit(main())
