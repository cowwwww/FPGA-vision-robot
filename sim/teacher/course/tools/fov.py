#!/usr/bin/env python3
"""fov.py: the camera's horizontal field of view, from one picture of something of known width at a known distance.

    python3 tools/fov.py --width_m 0.12 --distance_m 1.0 --cols 278 362
    python3 tools/fov.py --width_m 0.12 --distance_m 1.0 --grab grab1/frame.png --colour 152,5,17

Stand the thing (a red marker 0.12 m across, a sheet of A4 on its side...) straight ahead of the camera, at a measured
distance from the LENS, square to it. Then either read its left and right edges' columns off the picture yourself
(--cols, in the 640-wide picture the design receives), or give a frame grab (MP Resources 1.3: its frame.png) and the
thing's colour as the grab shows it (tools/colour_box.py measures it), and this finds the edges itself.

A pinhole camera puts an object W metres wide at D metres across W x f / D columns, where f is the focal length in
columns; the field of view across the 640 columns is 2 atan(320 / f). It prints the world file line that sets it
(camera hfov_deg=...), which changes where your simulated robot sees things (and, for a design that judges distance
by a thing's width, where it stops).
"""
import argparse, math, sys


def edges_from_grab(path, colour, tol):
    """The leftmost and rightmost columns, in a 640-wide picture, where the middle third of the rows has the colour."""
    from PIL import Image
    im = Image.open(path).convert("RGB")
    w, h = im.size
    px = im.load()
    cols = [x for x in range(w) for y in range(h // 3, 2 * h // 3, max(1, h // 60))
            if max(abs(px[x, y][k] - colour[k]) for k in range(3)) <= tol]
    if not cols:
        sys.exit("no pixel of colour %s (within %d) in the middle of %s: measure it with tools/colour_box.py" % (colour, tol, path))
    scale = 640.0 / w                                      # a frame grab is 320 wide: each of its columns is two of the 640
    return min(cols) * scale, (max(cols) + 1) * scale


def main():
    ap = argparse.ArgumentParser(description="The camera's horizontal field of view from one picture.")
    ap.add_argument("--width_m", type=float, required=True, help="the thing's width (m)")
    ap.add_argument("--distance_m", type=float, required=True, help="from the lens to the thing's front (m)")
    ap.add_argument("--cols", type=float, nargs=2, metavar=("LEFT", "RIGHT"), help="its edges' columns in the 640-wide picture")
    ap.add_argument("--grab", help="a frame grab's frame.png (MP Resources 1.3)")
    ap.add_argument("--colour", help="the thing's colour in the grab, R,G,B")
    ap.add_argument("--tol", type=int, default=40, help="how far a pixel's channels may be from it (default 40)")
    a = ap.parse_args()
    if a.cols:
        left, right = a.cols
    elif a.grab and a.colour:
        left, right = edges_from_grab(a.grab, [int(v) for v in a.colour.split(",")], a.tol)
    else:
        sys.exit("give --cols LEFT RIGHT, or --grab frame.png --colour R,G,B")
    px = right - left
    if px <= 0:
        sys.exit("the right edge must be to the right of the left one")
    f = px * a.distance_m / a.width_m
    hfov = 2.0 * math.degrees(math.atan(320.0 / f))
    print("the thing spans columns %.1f to %.1f: %.1f columns for %.3f m at %.3f m, so the focal length is %.0f columns" % (left, right, px, a.width_m, a.distance_m, f))
    print("the camera's horizontal field of view: %.1f degrees (the models assume 52)" % hfov)
    print("for your world file:  camera hfov_deg=%.1f" % hfov)
    if abs(left + right - 640.0) > 80:
        print("(the thing is %.0f columns off the middle: for the best answer, stand it straight ahead)" % abs((left + right) / 2 - 320))


if __name__ == "__main__":
    main()
