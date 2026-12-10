#!/usr/bin/env python3
"""colour_box.py PICTURE X0 Y0 X1 Y1 [--margin M]

Measure a thing's colour in a picture from the camera (a frame grab's frame.png, MP Resources 1.3), for the world
file and for your design's colour test. X0 Y0 X1 Y1 is a rectangle round the thing, in the picture's pixels (x across from
the left, y down from the top: any image viewer shows them), as tight as you can make it.

It prints:
  - the thing's colour as the world file writes it (colour=#RRGGBB): the colour of its lit side (the median of its
    brightest third), because the world model lights a ball from above and shades a cylinder itself;
  - a colour box for a colour test: the least level of the brightest channel (MIN_LEVEL) and the ranges of red minus
    green and green minus blue, on a 0..63 scale (the camera's RGB565 pixel with its 5-bit red and blue doubled),
    covering 90 % of those pixels, widened by --margin (default 4);
  - how many pixels that box takes inside the rectangle, and OUTSIDE it: the other things in the picture the
    design would take for yours. Tighten the box, or change the thing, until that is near 0.
Needs Pillow (pip install pillow).
"""
import sys
try:
    from PIL import Image
except ImportError:
    sys.exit("colour_box.py needs Pillow: pip install pillow")

def scale(p):                                  # an 8-bit RGB pixel as RGB565, then on a 0..63 scale (red, blue doubled)
    r, g, b = p[0] >> 3, p[1] >> 2, p[2] >> 3
    return 2 * r, g, 2 * b

def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, max(0, int(round(q * (len(v) - 1)))))]

def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    margin = int(sys.argv[sys.argv.index("--margin") + 1]) if "--margin" in sys.argv else 4
    if "--margin" in sys.argv: args.remove(str(margin))
    if len(args) != 5: sys.exit(__doc__)
    im = Image.open(args[0]).convert("RGB")
    x0, y0, x1, y1 = (int(a) for a in args[1:])
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1))
    W, H = im.size
    if not (0 <= x0 < x1 <= W and 0 <= y0 < y1 <= H): sys.exit(f"the rectangle must lie inside the {W} x {H} picture")
    px = im.load()
    inside = [px[x, y] for y in range(y0, y1) for x in range(x0, x1)]
    # the rectangle also holds some background: keep the pixels whose colour is furthest from the rectangle's edge
    edge = [px[x, y] for x in range(x0, x1) for y in (y0, y1 - 1)] + [px[x, y] for y in range(y0, y1) for x in (x0, x1 - 1)]
    er, eg, eb = (sorted(c[i] for c in edge)[len(edge) // 2] for i in range(3))
    dist = sorted(((p[0] - er) ** 2 + (p[1] - eg) ** 2 + (p[2] - eb) ** 2, p) for p in inside)
    thing = [p for d, p in dist[len(dist) // 3:]] if len(dist) > 9 else [p for d, p in dist]   # the two thirds least like the edge
    lit = sorted(thing, key=lambda p: max(p))[2 * len(thing) // 3:] or thing
    med = tuple(sorted(p[i] for p in lit)[len(lit) // 2] for i in range(3))
    sc = [scale(p) for p in thing]
    rg = [r - g for r, g, b in sc]; gb = [g - b for r, g, b in sc]; top = [max(c) for c in sc]
    box = dict(MIN_LEVEL=max(0, pct(top, 0.05) - margin), RG_MIN=max(-63, pct(rg, 0.05) - margin), RG_MAX=min(63, pct(rg, 0.95) + margin),
               GB_MIN=max(-63, pct(gb, 0.05) - margin), GB_MAX=min(63, pct(gb, 0.95) + margin))
    def takes(p):
        r, g, b = scale(p)
        return (max(r, g, b) >= box["MIN_LEVEL"] and box["RG_MIN"] <= r - g <= box["RG_MAX"] and box["GB_MIN"] <= g - b <= box["GB_MAX"])
    n_in = sum(takes(p) for p in inside)
    n_out = sum(takes(px[x, y]) for y in range(H) for x in range(W)) - n_in
    print(f"{args[0]}: {W} x {H}; the rectangle ({x0}, {y0}) to ({x1}, {y1}): {len(inside)} pixels, {len(thing)} of them taken as the thing")
    print(f"  its colour, for the world file:   colour=#{med[0]:02X}{med[1]:02X}{med[2]:02X}   (its lit side; grab it again in other light, and the"
          f" difference between the two is a vary line: vary <name> colour=+-n)")
    print(f"  on the 0..63 scale of RGB565:    red - green {pct(rg, 0.05)} .. {pct(rg, 0.95)}, green - blue {pct(gb, 0.05)} .. {pct(gb, 0.95)}, "
          f"brightest channel {pct(top, 0.05)} .. {pct(top, 0.95)} (90 % of its pixels)")
    print("  a colour box for a colour test, with a margin of %d:  MIN_LEVEL %d, RG_MIN %d, RG_MAX %d, GB_MIN %d, GB_MAX %d"
          % (margin, box["MIN_LEVEL"], box["RG_MIN"], box["RG_MAX"], box["GB_MIN"], box["GB_MAX"]))
    print(f"  that box takes {n_in} pixels inside the rectangle and {n_out} outside it" +
          ("" if n_out == 0 else ": something else in the picture has the colour too; tighten the box (a smaller --margin), or look for what it is"))

if __name__ == "__main__":
    main()
