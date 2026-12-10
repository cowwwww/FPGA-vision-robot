#!/usr/bin/env python3
"""plot_world.py FOLDER : a world-file run (tb/world_tb.sv) as pictures.

    reads  FOLDER/path.csv, FOLDER/objects.csv, FOLDER/sim.log, FOLDER/frames/frames.csv and the frames it lists
    writes FOLDER/path.png    from above: the robot's path, the objects, the moving things' paths and every touch;
                              beside it the target's bearing and range (or gap) against time, and the wheel speeds
           FOLDER/mission.gif what the design's camera saw, beside the view from above, one frame per saved frame
           FOLDER/frames/cam_<time>s.png  four of the camera frames (no Pillow needed), then deletes the .ppm frames

The world (cylinders, walkers, balls, tapes, the camera) comes from the log, which describes it; the mission can
add to the pictures with "[plot] ..." lines in the log (a band for the range plot, a stand-off circle).
path.png needs matplotlib and mission.gif needs Pillow; without them it says so and writes what it can.
"""
import csv, math, os, re, struct, sys, zlib
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Wedge, FancyArrow
except ImportError:
    plt = None
try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:
    Image = None

folder = sys.argv[1] if len(sys.argv) > 1 else "."
F = lambda name: os.path.join(folder, name)

# ---- what the bench wrote ----------------------------------------------------------------------------------
if not os.path.exists(F("path.csv")):
    sys.exit(print("no pictures: the run wrote no %s (see %s)" % (F("path.csv"), F("sim.log"))))
rows = list(csv.DictReader(open(F("path.csv"))))
if not rows:
    sys.exit("%s is empty: the simulation ended before its first 10 ms" % F("path.csv"))
P = {k: [float(r[k]) for r in rows] for k in rows[0]}
t = P["t_s"]
objs = {}                                                      # name -> list of (t, x, y, z)
if os.path.exists(F("objects.csv")):
    for r in csv.DictReader(open(F("objects.csv"))):
        objs.setdefault(r["name"], []).append((float(r["t_s"]), float(r["x_m"]), float(r["y_m"]), float(r["z_m"])))
log = open(F("sim.log"), errors="replace").read()
num = r"(-?[\d.]+)"
cyl = [(m.group(1), float(m.group(2)), float(m.group(3)), float(m.group(4)) / 2, "#" + m.group(5))
       for m in re.finditer(r'cylinder \d+ "([^"]*)": centre \(%s, %s\) m, diameter ([\d.]+) m, height [\d.]+ m, colour #([0-9a-f]{6})' % (num, num), log)]
walkers = {m.group(1): (float(m.group(2)) / 2, "#" + m.group(3))
           for m in re.finditer(r'walker \d+ "([^"]*)": starts at \(-?[\d.]+, -?[\d.]+\) m, diameter ([\d.]+) m, height [\d.]+ m, colour #([0-9a-f]{6})', log)}
bands = {m.group(1): "#" + m.group(2) for m in re.finditer(r'(?:walker|cylinder) \d+ "([^"]*)":[^\n]*a band of #([0-9a-f]{6})', log)}
balls = {m.group(1): (float(m.group(2)) / 2000.0, "#" + m.group(3))
         for m in re.finditer(r'ball \d+ "([^"]*)": centre \(-?[\d.]+, -?[\d.]+\) m, -?[\d.]+ m up, diameter ([\d.]+) mm, colour #([0-9a-f]{6})', log)}
tapes = [(float(a), float(b), float(c), float(d), float(w) / 1000, "#" + col)
         for a, b, c, d, w, col in re.findall(r'tape \d+: \(%s, %s\) to \(%s, %s\) m, (\d+) mm wide, colour #([0-9a-f]{6})' % (num, num, num, num), log)]
m = re.search(r"camera: ([\d.]+) deg wide, [\d.]+ m high, pitch -?[\d.]+ deg, ([\d.]+) m ahead", log)
hfov, cam_fwd = (float(m.group(1)), float(m.group(2))) if m else (52.0, 0.10)
events = [(float(a), kind, side, nm, float(sp)) for a, kind, side, nm, sp in
          re.findall(r'\[WORLD @([\d.]+) s\] (CONTACT|CRASH): the robot\'s ([a-z ]+?) (?:hits|runs into) (?:the (?:walker|wall|box|card) )?"([^"]*)" at ([\d.]+) m/s', log)]
plot = {}
for key, vals in re.findall(r"^\[plot\] (\S+) (-?[\d.][-\d. ]*)$", log, re.M):
    plot[key] = [float(v) for v in vals.split()]
target = (re.search(r"^\[plot\] target (\S+)$", log, re.M) or [None, None])[1]
# the world file itself (walls, boxes, cards, patches, lines, gates), through tools/world_file.py, when the log names it
world = None
m = re.search(r"\] read (\S+): \d+ object", log)
if m and os.path.exists(m.group(1)):
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import world_file
        ms = re.search(r"^SAMPLED: seed (\d+)", log, re.M)
        world = world_file.load(m.group(1), int(ms.group(1)) if ms else 0)
        if world.errors: world = None
    except Exception:
        world = None
blocks = [o for o in world.objects if o["kind"] == "block"] if world else []
result = "PASS" if re.search(r"^PASS", log, re.M) else "FAIL" if re.search(r"^FAILED", log, re.M) else "?"

INK, INK2, MUTED, GRID, SURF = "#0b0b0b", "#52514e", "#8a8984", "#e4e3df", "#fcfcfb"
BLUE, ORANGE, RED = "#2a78d6", "#eb6834", "#c0392b"

def lens(i):
    h = math.radians(P["heading_deg"][i])
    return P["x_m"][i] + cam_fwd * math.cos(h), P["y_m"][i] + cam_fwd * math.sin(h), h

def at_time(ts):                                               # the path row nearest to time ts
    return min(range(len(t)), key=lambda j: abs(t[j] - ts))

def obj_at(name, ts):                                          # where a moving thing was at time ts
    tr = objs.get(name)
    if not tr: return None
    return min(tr, key=lambda r: abs(r[0] - ts))[1:]

# ---- the area to show from above: the path, the objects, the moving things ---------------------------------------
xs = P["x_m"] + [c[1] for c in cyl] + [r[1] for tr in objs.values() for r in tr] + [o["x"] for o in blocks if o["sub"] != "wall"]
ys = P["y_m"] + [c[2] for c in cyl] + [r[2] for tr in objs.values() for r in tr] + [o["y"] for o in blocks if o["sub"] != "wall"]
pad = 0.35
x_lo, x_hi, y_lo, y_hi = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad

def path_png():
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "axes.edgecolor": MUTED,
                         "xtick.color": INK2, "ytick.color": INK2, "axes.facecolor": SURF, "figure.facecolor": SURF,
                         "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
                         "axes.spines.right": False, "legend.frameon": False})
    fig = plt.figure(figsize=(11, 6.2), dpi=110)
    gs = fig.add_gridspec(3, 2, width_ratios=[1.25, 1], hspace=0.45, wspace=0.18)
    ax = fig.add_subplot(gs[:, 0])
    if world:
        from matplotlib.patches import Polygon as Poly
        for p in world.patches:
            if p[0] == "disc": ax.add_patch(Circle((p[1], p[2]), p[3], color="#%02x%02x%02x" % p[4], zorder=1))
            else:
                c, s_ = math.cos(p[5]), math.sin(p[5])
                ax.add_patch(Poly([(p[1] + a * p[3] / 2 * c - b * p[4] / 2 * s_, p[2] + a * p[3] / 2 * s_ + b * p[4] / 2 * c)
                                   for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], color="#%02x%02x%02x" % p[6], zorder=1))
        for o in blocks:
            ax.add_patch(Poly([(o["x"] + a * o["hl"] * o["c"] - b * o["hw"] * o["s"], o["y"] + a * o["hl"] * o["s"] + b * o["hw"] * o["c"])
                               for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], fc="#%02x%02x%02x" % o["rgb"], ec="#3a3936", lw=0.6, zorder=3))
            if o["sub"] != "wall":
                ax.annotate(o["name"], (o["x"], o["y"]), xytext=(0, 9), textcoords="offset points", ha="center", color=INK2, fontsize=8)
        for g in world.gates:
            ax.plot([g[1], g[3]], [g[2], g[4]], color=MUTED, lw=1.2, ls=(0, (2, 2)), zorder=2)
    for x0, y0, x1, y1, w, col in tapes:
        ax.plot([x0, x1], [y0, y1], color=col if world else "#c9c6bd", lw=max(1.5, 4 * w / 0.05), solid_capstyle="butt", zorder=1)
    for nm, cx, cy, r, col in cyl:
        ax.add_patch(Circle((cx, cy), r, color=bands.get(nm, col), zorder=3))
        ax.annotate(nm, (cx, cy), xytext=(0, 9), textcoords="offset points", ha="center", color=INK2, fontsize=8)
    if "standoff_m" in plot and target:
        tr = [c for c in cyl if c[0] == target]
        if tr:
            ax.add_patch(Circle(tr[0][1:3], plot["standoff_m"][0], fill=False, ls=(0, (3, 3)), lw=1, ec=MUTED, zorder=2))
    for nm, tr in objs.items():                               # the moving things: their tracks, and where they ended
        r, col = walkers.get(nm) or balls.get(nm) or (0.03, MUTED)
        col = bands.get(nm, col)
        ax.plot([q[1] for q in tr], [q[2] for q in tr], color=col, lw=1.2, ls=(0, (4, 2)), zorder=2)
        for q in tr[::max(1, len(tr) // 8)]:
            ax.add_patch(Circle((q[1], q[2]), r, fill=False, ec=col, lw=0.8, alpha=0.5, zorder=2))
        ax.add_patch(Circle((tr[-1][1], tr[-1][2]), r, color=col, zorder=3))
        ax.annotate(nm, (tr[0][1], tr[0][2]), xytext=(0, 9), textcoords="offset points", ha="center", color=INK2, fontsize=8)
    for i, alpha in ((0, 0.10), (len(rows) - 1, 0.16)):       # the camera's view at the start and the end
        lx, ly, h = lens(i)
        ax.add_patch(Wedge((lx, ly), 0.45, math.degrees(h) - hfov / 2, math.degrees(h) + hfov / 2, color=BLUE, alpha=alpha, lw=0, zorder=2))
    ax.plot(P["x_m"], P["y_m"], color=BLUE, lw=2, zorder=4)
    for te, kind, side, nm, sp in events:                     # every touch, where the robot was
        k = at_time(te)
        ax.plot(P["x_m"][k], P["y_m"][k], marker="*", ms=13, color=RED if kind == "CRASH" else ORANGE, mec=INK, mew=0.6, zorder=6)
        ax.annotate("%s %.2f s" % ("crash" if kind == "CRASH" else "hit", te), (P["x_m"][k], P["y_m"][k]), xytext=(8, -12),
                    textcoords="offset points", color=INK, fontsize=8)
    same = math.hypot(P["x_m"][-1] - P["x_m"][0], P["y_m"][-1] - P["y_m"][0]) < 0.05
    for i, label in ((0, "start" if not same else ""), (len(rows) - 1, "end" if not same else "start and end")):
        h = math.radians(P["heading_deg"][i])
        ax.add_patch(FancyArrow(P["x_m"][i], P["y_m"][i], 0.12 * math.cos(h), 0.12 * math.sin(h), width=0.012, head_width=0.045,
                                head_length=0.04, length_includes_head=True, color=INK, zorder=5))
        ax.annotate(label, (P["x_m"][i], P["y_m"][i]), xytext=(-6, -12), textcoords="offset points", color=INK, fontsize=8, ha="right")
    ax.set_xlim(x_lo, x_hi); ax.set_ylim(y_lo, y_hi)
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("From above: the path, what moved (dashed), each touch (star)", fontsize=9, color=INK2, loc="left")

    def marks(a):
        for te, kind, side, nm, sp in events:
            a.axvline(te, color=RED if kind == "CRASH" else ORANGE, lw=1, ls=(0, (2, 2)))
    who = target or "the target"
    a1 = fig.add_subplot(gs[0, 1])
    a1.axhline(0, color=MUTED, lw=0.8)
    a1.plot(t, P["target_bearing_deg"], color=BLUE, lw=2)
    a1.axhspan(-hfov / 2, hfov / 2, color=GRID, lw=0, alpha=0.6)
    marks(a1)
    a1.set_ylabel("deg")
    a1.set_title("Bearing of %s from the camera axis (+ = left; band = in the picture's width)" % who, fontsize=9, color=INK2, loc="left")
    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    use_gap = "band_m" in plot
    key = "target_gap_m" if use_gap else "target_range_m"
    if use_gap:
        a2.axhspan(plot["band_m"][0], plot["band_m"][1], color=GRID, lw=0)
    if "keep_m" in plot:
        a2.axhline(plot["keep_m"][0], color=MUTED, lw=0.8)
    if "standoff_m" in plot:
        a2.axhline(plot["standoff_m"][0], color=MUTED, lw=0.8)
    a2.plot(t, P[key], color=BLUE, lw=2, label="true")
    if use_gap:
        son = [(tt, s / 1000.0) for tt, s in zip(t, P["sonar_mm"]) if s >= 0]
        if son:
            a2.plot([q[0] for q in son], [q[1] for q in son], color=ORANGE, lw=1, label="the ultrasonic sensor hears")
        a2.legend(loc="upper right", fontsize=7, ncol=2)
    marks(a2)
    a2.set_ylabel("m")
    a2.set_title(("Gap from the ultrasonic sensor to %s (band: the mission's)" if use_gap else "Range from the lens to %s") % who,
                 fontsize=9, color=INK2, loc="left")
    a3 = fig.add_subplot(gs[2, 1], sharex=a1)
    a3.step(t, P["cmd_left"], where="post", color=BLUE, lw=1, ls=(0, (3, 2)))
    a3.plot(t, P["v_left"], color=BLUE, lw=2, label="left wheel")
    a3.step(t, P["cmd_right"], where="post", color=ORANGE, lw=1, ls=(0, (3, 2)))
    a3.plot(t, P["v_right"], color=ORANGE, lw=2, label="right wheel")
    marks(a3)
    a3.set_ylabel("m/s"); a3.set_xlabel("time (s)")
    a3.set_title("Wheel speeds: what the commands ask for (dashed), what the wheels did (solid)", fontsize=9, color=INK2, loc="left")
    lo, hi = a3.get_ylim(); a3.set_ylim(lo, hi + 0.3 * (hi - lo))
    a3.legend(loc="upper right", fontsize=7, ncol=2)
    name = os.path.basename(os.path.normpath(folder))
    fig.suptitle("Robot in the loop: %s, %s" % (name, result), x=0.06, ha="left", fontsize=11, color=INK)
    fig.savefig(F("path.png"), bbox_inches="tight")
    print("wrote", F("path.png"))

if plt is None:
    print("no path.png: it needs matplotlib (pip install matplotlib); path.csv has the whole path")
else:
    path_png()

# ---- the saved camera frames -------------------------------------------------------------------------------------
idx = F("frames/frames.csv")
frames = [r for r in csv.DictReader(open(idx))] if os.path.exists(idx) else []
frames = [f for f in frames if os.path.exists(f["file"])]

def read_ppm(path):
    data = open(path, "rb").read()
    parts = data.split(b"\n", 3)
    w, h = (int(v) for v in parts[1].split())
    return w, h, parts[3][:w * h * 3]

def write_png_x2(path, w, h, rgb):
    rows_out = []
    for yy in range(h):
        line = rgb[yy * w * 3:(yy + 1) * w * 3]
        wide = b"".join(line[i:i + 3] * 2 for i in range(0, len(line), 3))
        rows_out += [b"\x00" + wide] * 2
    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xffffffff)
    open(path, "wb").write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 2 * w, 2 * h, 8, 2, 0, 0, 0))
                           + chunk(b"IDAT", zlib.compress(b"".join(rows_out), 9)) + chunk(b"IEND", b""))

if frames and Image is None:
    print("no mission.gif: it needs Pillow (pip install pillow)")
elif frames:
    S = 240
    span = max(x_hi - x_lo, y_hi - y_lo)
    cxm, cym = (x_lo + x_hi) / 2, (y_lo + y_hi) / 2
    def px(x, y):
        return ((x - cxm) / span + 0.5) * S, (0.5 - (y - cym) / span) * S
    def disc(d, x, y, r, col, outline=None):
        (u0, v0), (u1, v1) = px(x - r, y + r), px(x + r, y - r)
        u0, u1 = min(u0, u1 - 3), max(u1, u0 + 3); v0, v1 = min(v0, v1 - 3), max(v1, v0 + 3)   # at least 3 pixels
        d.ellipse([u0, v0, u1, v1], fill=col, outline=outline)
    font = ImageFont.load_default()
    images = []
    for f in frames:
        ts = float(f["t_s"]); k = at_time(ts)
        cam = Image.open(f["file"]).convert("RGB").resize((320, 240), Image.NEAREST)
        top = Image.new("RGB", (S, S), SURF); d = ImageDraw.Draw(top)
        for g in range(int(math.floor((cxm - span) * 2)), int(math.ceil((cxm + span) * 2)) + 1):
            d.line([px(g / 2, cym - span), px(g / 2, cym + span)], fill=GRID)
        for g in range(int(math.floor((cym - span) * 2)), int(math.ceil((cym + span) * 2)) + 1):
            d.line([px(cxm - span, g / 2), px(cxm + span, g / 2)], fill=GRID)
        lx, ly, h = lens(k)
        d.polygon([px(lx, ly)] + [px(lx + 0.5 * math.cos(h + math.radians(a)), ly + 0.5 * math.sin(h + math.radians(a)))
                                  for a in (-hfov / 2, 0, hfov / 2)], fill="#d6e4f5")
        if world:
            for p in world.patches:
                if p[0] == "disc": disc(d, p[1], p[2], p[3], tuple(p[4]))
                else:
                    c, s_ = math.cos(p[5]), math.sin(p[5])
                    d.polygon([px(p[1] + a * p[3] / 2 * c - b * p[4] / 2 * s_, p[2] + a * p[3] / 2 * s_ + b * p[4] / 2 * c)
                               for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], fill=tuple(p[6]))
            for o in blocks:
                d.polygon([px(o["x"] + a * o["hl"] * o["c"] - b * o["hw"] * o["s"], o["y"] + a * o["hl"] * o["s"] + b * o["hw"] * o["c"])
                           for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], fill=tuple(o["rgb"]), outline=(58, 57, 54))
        for x0, y0, x1, y1, w, col in tapes:
            d.line([px(x0, y0), px(x1, y1)], fill="#c9c6bd", width=4)
        for nm, cx, cy, r, col in cyl:
            disc(d, cx, cy, r, bands.get(nm, col))
        for nm, tr in objs.items():
            q = obj_at(nm, ts)
            r, col = walkers.get(nm) or balls.get(nm) or (0.03, MUTED)
            disc(d, q[0], q[1], r, bands.get(nm, col), outline=INK if nm in balls else None)
        d.line([px(P["x_m"][j], P["y_m"][j]) for j in range(k + 1)] or [px(P["x_m"][0], P["y_m"][0])] * 2, fill=BLUE, width=2)
        rx, ry = P["x_m"][k], P["y_m"][k]
        nose = px(rx + 0.11 * math.cos(h), ry + 0.11 * math.sin(h))
        lft = px(rx + 0.07 * math.cos(h + 2.4), ry + 0.07 * math.sin(h + 2.4))
        rgt = px(rx + 0.07 * math.cos(h - 2.4), ry + 0.07 * math.sin(h - 2.4))
        d.polygon([nose, lft, rgt], fill=INK)
        for te, kind, side, nm, sp in events:
            if te <= ts:
                kk = at_time(te)
                u, v = px(P["x_m"][kk], P["y_m"][kk])
                d.text((u + 4, v - 6), "*", fill=RED if kind == "CRASH" else ORANGE, font=font)
        frame = Image.new("RGB", (320 + S, 240 + 34), SURF)
        frame.paste(cam, (0, 0)); frame.paste(top, (320, 0))
        dd = ImageDraw.Draw(frame)
        dd.text((6, 244), "t = %.2f s   the design's camera view (left), from above (right)" % ts, fill=INK, font=font)
        hit = [e for e in events if e[0] <= ts]
        dd.text((6, 258), "%s   bearing %+.1f deg   range %.2f m   asked for L %+.3f R %+.3f m/s"
                % ("hit at %.2f s" % hit[0][0] if hit else "      ", P["target_bearing_deg"][k], P["target_range_m"][k],
                   P["cmd_left"][k], P["cmd_right"][k]), fill=INK2, font=font)
        images.append(frame)
    gif = F("mission.gif")
    times = [float(f["t_s"]) for f in frames]
    step = int(round(1000.0 * (times[-1] - times[0]) / (len(times) - 1))) if len(times) > 1 else 80
    step = max(20, step)
    hold = max(0, int(round(720.0 / step)) - 1)
    images[0].save(gif, save_all=True, append_images=images[1:] + [images[-1]] * hold, duration=step, loop=0)
    print("wrote %s: %d frames" % (gif, len(images)))

if frames:
    keep = sorted(set([0, len(frames) // 3, 2 * len(frames) // 3, len(frames) - 1]))
    for i in keep:
        write_png_x2(F("frames/cam_%05.2fs.png" % float(frames[i]["t_s"])), *read_ppm(frames[i]["file"]))
    for f in frames:
        os.remove(f["file"])
