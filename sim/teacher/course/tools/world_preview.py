#!/usr/bin/env python3
"""world_preview.py WORLD [--pose X,Y,DEG] [--seed N] [--out PNG] [--map PNG] [--view PNG] [--check]

A world file in seconds, without a simulation: from above (everything in it, the robot, what the camera can see,
the ultrasonic sensors' beams and what each would read) and the camera's view from the robot's start, as the
design would receive it. Use it while you write a world: change a line, run it, look.

    --pose X,Y,DEG  look from here instead of the world file's robot line (metres, metres, degrees)
    --seed N        draw the vary lines' ranges as a run with +seed=N does (0, the default: the plain values)
    --out PNG       the map and the view side by side (default: preview.png beside the world file)
    --map PNG       the map alone        --view PNG   the camera's view alone (640 x 480)
    --check         only read the file and report its mistakes (no pictures; exit status 1 if there are any)

Needs numpy and matplotlib (the view alone needs only numpy and Pillow or matplotlib). The pictures follow the
simulation's world (tools/world_file.py draws with the same rays and colours), so what you see here is what your
design will see, to within a pixel at the edges.
"""
import argparse, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world_file as wf


def hexrgb(c):
    return "#%02x%02x%02x" % tuple(int(v) for v in c)


def extent_of(w, poses=()):
    xs, ys = [], []
    for o in w.objects:
        if o["kind"] == "block":
            for sx in (-1, 1):
                for sy in (-1, 1):
                    xs.append(o["x"] + sx * o["hl"] * o["c"] - sy * o["hw"] * o["s"]); ys.append(o["y"] + sx * o["hl"] * o["s"] + sy * o["hw"] * o["c"])
        else:
            xs += [o["x"] - o["r"], o["x"] + o["r"]]; ys += [o["y"] - o["r"], o["y"] + o["r"]]
            for p in o.get("path", []):
                xs.append(p[0]); ys.append(p[1])
    for t in w.tapes:
        xs += [t[0], t[2]]; ys += [t[1], t[3]]
    for p in w.patches:
        r = p[3] if p[0] == "disc" else math.hypot(p[3], p[4]) / 2
        xs += [p[1] - r, p[1] + r]; ys += [p[2] - r, p[2] + r]
    for (x, y, h) in poses:
        xs += [x - 0.3, x + 0.3]; ys += [y - 0.3, y + 0.3]
    if not xs:
        return -0.5, 2.5, -1.5, 1.5
    pad = 0.3
    return min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad


def draw_map(ax, w, pose=None, readings=None, extent=None, labels=True, fov_m=2.5):
    """The world from above on a matplotlib axes: floor marks, walls, boxes, cards, cylinders, walkers (and their
    paths), balls (and how they move), and, at pose, the robot, its camera's field of view and its sonar beams."""
    from matplotlib.patches import Circle, Polygon, Wedge, FancyArrow, Rectangle
    x_lo, x_hi, y_lo, y_hi = extent or extent_of(w, [pose] if pose else [])
    ax.add_patch(Rectangle((x_lo, y_lo), x_hi - x_lo, y_hi - y_lo, color=hexrgb(wf.mix_rgb(w.floor, (255, 255, 255), 0.55)), zorder=0))
    if w.grid:
        g = 0.5
        for gx in [i * g for i in range(int(math.floor(x_lo / g)), int(math.ceil(x_hi / g)) + 1)]:
            ax.plot([gx, gx], [y_lo, y_hi], color="#ffffff", lw=0.6, zorder=0.5)
        for gy in [i * g for i in range(int(math.floor(y_lo / g)), int(math.ceil(y_hi / g)) + 1)]:
            ax.plot([x_lo, x_hi], [gy, gy], color="#ffffff", lw=0.6, zorder=0.5)

    def rect(cx, cy, ln, wd, c, s, **kw):
        pts = [(cx + a * ln / 2 * c - b * wd / 2 * s, cy + a * ln / 2 * s + b * wd / 2 * c) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        return Polygon(pts, closed=True, **kw)
    for p in w.patches:
        if p[0] == "disc":
            ax.add_patch(Circle((p[1], p[2]), p[3], color=hexrgb(p[4]), zorder=1))
        else:
            ax.add_patch(rect(p[1], p[2], p[3], p[4], math.cos(p[5]), math.sin(p[5]), color=hexrgb(p[6]), zorder=1))
    for (x0, y0, x1, y1, tw, rgb) in w.tapes:
        ln = math.hypot(x1 - x0, y1 - y0)
        if ln > 0:
            ax.add_patch(rect((x0 + x1) / 2, (y0 + y1) / 2, ln, tw, (x1 - x0) / ln, (y1 - y0) / ln, color=hexrgb(rgb), zorder=2))
    for (jx, jy, jr, rgb) in w.joints:
        ax.add_patch(Circle((jx, jy), jr, color=hexrgb(rgb), zorder=2))
    for o in w.objects:
        col = hexrgb(o["rgb"])
        if o["kind"] == "block":
            ax.add_patch(rect(o["x"], o["y"], 2 * o["hl"], 2 * o["hw"], o["c"], o["s"], fc=col, ec="#3a3936", lw=0.6, zorder=4))
            if o["sub"] == "card":                                # which way it faces
                fx, fy = o["s"], -o["c"]
                ax.add_patch(FancyArrow(o["x"], o["y"], 0.12 * fx, 0.12 * fy, width=0.006, head_width=0.03, head_length=0.03,
                                        color="#3a3936", zorder=5))
            if labels and o["sub"] != "wall":
                ax.annotate(o["name"], (o["x"], o["y"]), xytext=(0, 8), textcoords="offset points", ha="center", fontsize=7, color="#3a3936")
        elif o["kind"] == "cyl":
            if o.get("walker") and o.get("path"):
                px, py = [o["x"]] + [p[0] for p in o["path"]], [o["y"]] + [p[1] for p in o["path"]]
                if o.get("loop"):
                    px.append(o["x"]); py.append(o["y"])
                ax.plot(px, py, color=col, lw=1.2, ls=(0, (4, 2)), zorder=3)
                for i in range(len(px) - 1):
                    ax.annotate("", (px[i + 1], py[i + 1]), (px[i], py[i]), arrowprops=dict(arrowstyle="->", color=col, lw=1), zorder=3)
            ax.add_patch(Circle((o["x"], o["y"]), o["r"], color=hexrgb(o["band"][2]) if o.get("band") else col, zorder=4))
            if o.get("band"):
                ax.add_patch(Circle((o["x"], o["y"]), o["r"] * 0.6, color=col, zorder=4.1))
            if labels:
                ax.annotate(o["name"], (o["x"], o["y"]), xytext=(0, 9), textcoords="offset points", ha="center", fontsize=7, color="#3a3936")
        else:
            ax.add_patch(Circle((o["x"], o["y"]), max(o["r"], 0.012), fc=col, ec="#0b0b0b", lw=0.6, zorder=4))
            if o["speed"] > 0:
                h = o["heading_deg"] * wf.DEG; L = 0.25
                ax.add_patch(FancyArrow(o["x"], o["y"], L * math.cos(h), L * math.sin(h), width=0.008, head_width=0.035, head_length=0.035,
                                        color=col, zorder=4))
                if labels:
                    ax.annotate("%s: %.2f m/s from %.1f s%s" % (o["name"], o["speed"], o["start"], ", thrown" if o["up"] > 0 or o["z"] > o["r"] + 1e-6 else ""),
                                (o["x"], o["y"]), xytext=(0, -12), textcoords="offset points", ha="center", fontsize=7, color="#3a3936")
            elif labels:
                ax.annotate(o["name"], (o["x"], o["y"]), xytext=(0, 8), textcoords="offset points", ha="center", fontsize=7, color="#3a3936")
    if pose:
        x, y, hd = pose; h = hd * wf.DEG; c, s = math.cos(h), math.sin(h); R = w.robot; cam = w.camera
        lx, ly = x + cam["fwd"] * c, y + cam["fwd"] * s
        ax.add_patch(Wedge((lx, ly), fov_m, hd - cam["hfov_deg"] / 2, hd + cam["hfov_deg"] / 2, color="#2a78d6", alpha=0.13, lw=0, zorder=2.5))
        for k, sn in enumerate(w.sonars):
            sx, sy = x + sn["fwd"] * c - sn["left"] * s, y + sn["fwd"] * s + sn["left"] * c
            r_mm = readings[k] if readings else -1
            ax.add_patch(Wedge((sx, sy), (r_mm / 1000.0) if r_mm >= 0 else 1.0, hd + sn["angle_deg"] - sn["half_deg"],
                               hd + sn["angle_deg"] + sn["half_deg"], color="#eb6834", alpha=0.22 if r_mm >= 0 else 0.10, lw=0, zorder=2.6))
            if labels:
                a = (hd + sn["angle_deg"]) * wf.DEG
                ax.annotate("%s: %s" % (sn["name"], "%d mm" % r_mm if r_mm >= 0 else "nothing"), (sx + 0.35 * math.cos(a), sy + 0.35 * math.sin(a)),
                            ha="center", fontsize=7, color="#a8471f", zorder=6)
        cx, cy = x + R["centre"] * c, y + R["centre"] * s
        ax.add_patch(rect(cx, cy, R["length"], R["width"], c, s, fc="#0b0b0b", alpha=0.85, zorder=5))
        ax.add_patch(Polygon([(x + 0.10 * c, y + 0.10 * s), (x - 0.05 * c - 0.06 * s, y - 0.05 * s + 0.06 * c),
                              (x - 0.05 * c + 0.06 * s, y - 0.05 * s - 0.06 * c)], closed=True, color="#fcfcfb", zorder=5.5))
    ax.set_xlim(x_lo, x_hi); ax.set_ylim(y_lo, y_hi); ax.set_aspect("equal")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")


def save_png(path, img):
    try:
        from PIL import Image
        Image.fromarray(img).save(path)
    except ImportError:
        import matplotlib.image as mpimg
        mpimg.imsave(path, img)


def main():
    ap = argparse.ArgumentParser(description="Preview a robot-in-the-loop world file: from above, and the camera's view.")
    ap.add_argument("world"); ap.add_argument("--pose"); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out"); ap.add_argument("--map"); ap.add_argument("--view"); ap.add_argument("--check", action="store_true")
    a = ap.parse_args()
    w = wf.load(a.world, a.seed)
    if w.errors:
        for f, ln, msg in w.errors:
            print("ERROR in %s, line %d: %s" % (f, ln, msg))
        print("%d mistake(s) in %s: fix them and run again." % (len(w.errors), a.world))
        sys.exit(1)
    n_obj = len(w.objects)
    print("%s: %d thing(s), %d strip(s) of tape (%d line(s), %d bay(s)), %d patch(es), %d ultrasonic sensor(s)%s" %
          (a.world, n_obj, len(w.tapes), w.n_lines, w.n_bays, len(w.patches), len(w.sonars),
           "; seed %d drew: %s" % (a.seed, " ".join(w.sampled)) if a.seed and w.sampled else ""))
    for msg in wf.warnings(w):
        print("WARNING:", msg)
    if w.expects:
        print("  the mission (expect lines, checked by the simulation): " + "; ".join(e for _, e in w.expects))
    if w.hidden:
        print("  hidden until an event shows them (so not drawn here): " + ", ".join(w.hidden))
    if a.check:
        return
    if a.pose:
        x, y, hd = (float(v) for v in a.pose.split(","))
    else:
        x, y, hd = w.robot["x"], w.robot["y"], w.robot["heading_deg"]
    readings = [wf.sonar_range_mm(w, k, x, y, hd) for k in range(len(w.sonars))]
    for sn, r in zip(w.sonars, readings):
        print("  ultrasonic sensor %s (TRIG GPIO_1[%d], ECHO GPIO_1[%d]): %s" % (sn["name"], sn["trig"], sn["echo"], "%d mm" % r if r >= 0 else "nothing in range"))
    view = wf.design_view(wf.render(w, x, y, hd))
    if a.view:
        save_png(a.view, view); print("wrote", a.view)
    out = a.out or (None if (a.map or a.view) else os.path.join(os.path.dirname(a.world) or ".", "preview.png"))
    if not (out or a.map):
        return
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit("no map: it needs matplotlib (pip install matplotlib)")
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#8a8984", "xtick.color": "#52514e", "ytick.color": "#52514e",
                         "axes.labelcolor": "#52514e", "figure.facecolor": "#fcfcfb"})
    if a.map:
        fig, ax = plt.subplots(figsize=(7, 6), dpi=120)
        draw_map(ax, w, (x, y, hd), readings)
        ax.set_title("%s from above" % os.path.basename(a.world), fontsize=10, loc="left")
        fig.savefig(a.map, bbox_inches="tight"); plt.close(fig); print("wrote", a.map)
    if out:
        fig = plt.figure(figsize=(13, 5.4), dpi=110)
        gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.15], wspace=0.08)
        ax = fig.add_subplot(gs[0, 0]); draw_map(ax, w, (x, y, hd), readings)
        ax.set_title("From above: the robot at (%.2f, %.2f) m facing %.0f deg" % (x, y, hd), fontsize=9, loc="left", color="#52514e")
        av = fig.add_subplot(gs[0, 1]); av.imshow(view); av.set_xticks([]); av.set_yticks([])
        av.set_title("What the design receives from the camera (640 x 480)", fontsize=9, loc="left", color="#52514e")
        fig.suptitle("%s%s" % (os.path.basename(a.world), ", seed %d" % a.seed if a.seed else ""), x=0.06, ha="left", fontsize=11)
        fig.savefig(out, bbox_inches="tight"); plt.close(fig); print("wrote", out)


if __name__ == "__main__":
    main()
