"""world_file.py -- the robot-in-the-loop world in Python: read a world file and draw it, as tb/robot_world.sv does.

    import world_file
    w = world_file.load("my.world", seed=0)        # w.errors: [(file, line, message)], empty when the file is good
    scene = world_file.render(w, x, y, heading_deg) # what the camera's sensor sees (244 x 328 x 3, upside down as mounted)
    view = world_file.design_view(scene)           # what a design receives: 480 x 640 x 3, upright, RGB565's colours

The reader follows tb/robot_world.sv's rules and messages (the same kinds, keys, defaults, named colours, include,
repeat and vary lines), and with a seed it draws the same values as a simulation run with +seed=N. The drawing is
the same ray casting (the same rays, shading and colours), so a picture here matches the simulation's to within a
pixel or two at the edges. tools/world_preview.py uses it to show a world in seconds; tools/plot_world.py to draw
a run. Needs numpy.
"""
import math, os, re
import numpy as np

PI = 3.14159265358979                      # robot_world.sv's own value, so the numbers agree to the last bit
DEG = PI / 180.0
ARRAY_W, ARRAY_H, SCENE_W, SCENE_H = 656, 488, 328, 244
SONAR_MAX_M = 4.5

COLOURS = {"red": (208, 32, 32), "orange": (255, 122, 28), "yellow": (240, 208, 32), "green": (48, 160, 64),
           "blue": (48, 80, 192), "purple": (112, 64, 160), "pink": (240, 128, 176), "white": (244, 244, 240),
           "black": (20, 20, 20), "grey": (128, 128, 128), "gray": (128, 128, 128), "brown": (140, 110, 74),
           "cyan": (48, 176, 192), "magenta": (192, 48, 160), "tennis": (204, 224, 64), "gold": (212, 160, 32),
           "cream": (232, 224, 200)}
KEYS = {
    "robot":    "x_m y_m heading_deg v_per_pwm_mmps deadband track_m tau_s latency_s length_mm width_mm height_mm capture_mm bin_mm bin_height_m bin_fwd_m",
    "gate":     "name x0_m y0_m x1_m y1_m",
    "light":    "gain tint",
    "camera":   "height_m pitch_deg hfov_deg fwd_m",
    "sonar":    "fwd_m half_deg height_m name left_m angle_deg trig echo noise_mm dropout max_incidence_deg",
    "floor":    "colour grid tile_mm grout_mm grout_colour",
    "cylinder": "name x_m y_m diameter_mm height_mm colour band_mm band_colour echo",
    "walker":   "name x_m y_m diameter_mm height_mm colour band_mm band_colour echo speed_mps path_m start_s pause_s loop",
    "ball":     "name x_m y_m diameter_mm colour height_m speed_mps heading_deg up_mps start_s roll_decel_mps2 bounce echo",
    "tape":     "x0_m y0_m x1_m y1_m width_mm colour",
    "wall":     "name x0_m y0_m x1_m y1_m height_mm thickness_mm colour echo",
    "room":     "name x0_m y0_m x1_m y1_m height_mm thickness_mm colour echo",
    "box":      "name x_m y_m length_mm width_mm height_mm heading_deg colour echo",
    "card":     "name x_m y_m width_mm height_mm above_mm facing_deg colour bars bar_colour echo",
    "line":     "name points_m width_mm colour loop",
    "path":     "name points_m width_mm colour loop",
    "patch":    "name x_m y_m diameter_mm length_mm width_mm heading_deg colour",
    "bay":      "name x_m y_m heading_deg depth_mm width_mm line_mm colour open",
}
KEYS = {k: v.split() for k, v in KEYS.items()}
NO_RANGE = {"name", "echo", "loop", "grid", "path_m", "band_mm", "points_m", "bars", "open", "trig", "echo", "capture_mm", "bin_mm"}
NAMED = {"cylinder", "walker", "ball", "wall", "room", "box", "card", "line", "path", "patch", "bay", "gate"}


def mix32(v):
    v &= 0xFFFFFFFF
    v ^= v >> 16; v = (v * 0x7FEB352D) & 0xFFFFFFFF; v ^= v >> 15; v = (v * 0x846CA68B) & 0xFFFFFFFF; v ^= v >> 16
    return v


def is_number(s):
    return re.fullmatch(r"[-+]?(\d+\.?\d*|\.\d+)([eE][-+]?\d+)?", s) is not None


class World:
    """Everything a world file says, in robot_world.sv's units (metres, radians inside, RGB tuples)."""
    def __init__(self):
        self.errors = []
        self.seed = 0
        self.robot = dict(x=0.0, y=0.0, heading_deg=0.0, given=False, length=0.252, width=0.230, height=0.20, centre=0.0)
        self.chassis = {}                                  # v_per_pwm_mmps, deadband, track_m, tau_s, latency_s if given
        self.camera = dict(height=0.20, pitch_deg=0.0, hfov_deg=52.0, fwd=0.10, upside_down=True, axis_col=328.0, axis_row=242.0)
        self.sonars = [dict(name="front", fwd=0.12, left=0.0, angle_deg=0.0, half_deg=15.0, height=0.10, trig=27, echo=29, max_incidence_deg=45.0)]
        self.sonar_moved = False
        self.floor = (0x7C, 0x70, 0x62); self.horizon = (0x9A, 0x92, 0x84); self.grid_rgb = (0x5E, 0x54, 0x48); self.grid = True; self.grid_step = 0.5; self.grid_half = 0.012
        self.objects = []          # dicts: kind (cyl, ball, block), name, x, y, z, r, top, rgb, echo, + per kind
        self.tapes = []            # (x0, y0, x1, y1, width, rgb)
        self.joints = []           # (x, y, r, rgb)
        self.patches = []          # ("disc", x, y, r, rgb) or ("rect", x, y, length, width, heading_rad, rgb)
        self.n_lines = 0
        self.capture = None        # (depth, width) m, from the robot line's capture_mm
        self.bin = None            # (length, width, rim height or -1, centre ahead or None) m, from bin_mm, bin_height_m, bin_fwd_m
        self.patch_names = []      # each patch's name, in w.patches' order
        self.hidden = []           # the names an event line shows (hidden until then): left out of the drawing
        self.gates = []            # (name, x0, y0, x1, y1)
        self.places = []           # names of bays and patches
        self.light = (1.0, (255, 255, 255))
        self.expects = []          # (line, the words)
        self.events = []           # (line, the words)
        self.n_bays = 0
        self.sampled = []

    def find(self, name):
        for i, o in enumerate(self.objects):
            if o["name"] == name:
                return i
        return -1


def _rgb(c):
    return tuple(int(v) for v in c)


class _Reader:
    """tb/robot_world.sv's read_file(), read_pass() and parse_line(), line for line."""
    def __init__(self, w, seed):
        self.w = w; self.seed = seed; w.seed = seed
        self.vary = []             # dicts: name, key, val, line, word, fidx, fname, used
        self.fidx = {}; self.nfiles = 0
        self.file = ""; self.line = 0; self.cur_fidx = 0
        self.rep_n = 0; self.rep_i = 0; self.rep_pending = False; self.rep_d = (0.0, 0.0, 0.0)
        self.n_auto = 1
        self.toks = []
        self.goals = []            # the expect lines' goals: dicts kind, name, list, via, file, line
        self.evts = []             # the event lines: dicts name, act, target, near, file, line
        self.max_s = False; self.to_end = False

    def err(self, msg, file=None, line=None):
        self.w.errors.append((file or self.file, self.line if line is None else line, msg))

    def draw(self, line, word):
        h = mix32(self.seed ^ 0x9E3779B9)
        h = mix32(h ^ ((line * 0x85EBCA6B) & 0xFFFFFFFF))
        h = mix32(h ^ ((word * 0xC2B2AE35) & 0xFFFFFFFF))
        return h / 4294967296.0

    @staticmethod
    def split(line):
        out = []
        for t in line.replace("\t", " ").replace("\r", " ").replace("\n", " ").split(" "):
            if not t:
                continue
            if t.startswith("#"):
                break
            out.append(t)
        return out

    def number(self, key, v, range_ok, dline, dword):
        p = v.find("+-")
        mid = half = 0.0; ranged = False
        if p > 0:
            a, b = v[:p], v[p + 2:]
            if not (is_number(a) and is_number(b)):
                return self._not_number(key, v)
            mid, half, ranged = float(a), abs(float(b)), True
        else:
            p = v.find("..")
            if p > 0:
                a, b = v[:p], v[p + 2:]
                if not (is_number(a) and is_number(b)):
                    return self._not_number(key, v)
                a, b = float(a), float(b)
                if b < a:
                    self.err("%s=%s: a range goes from the smaller to the larger" % (key, v)); return a, False, False
                mid, half, ranged = (a + b) / 2.0, (b - a) / 2.0, True
            elif not is_number(v):
                return self._not_number(key, v)
            else:
                mid = float(v)
        if ranged and not range_ok:
            self.err("%s=%s: a range goes on a vary line, so that the plain value is what a run without a seed uses" % (key, v))
            return mid, True, False
        if not ranged:
            return mid, True, False
        return mid + half * (2.0 * self.draw(dline, dword) - 1.0), True, True

    def _not_number(self, key, v):
        self.err("%s=%s is not a number (write it like 0.45; a range, on a vary line, like 0.3..0.6 or +-0.15)" % (key, v))
        return 0.0, False, False

    def colour(self, key, v, range_ok, dline, dword):
        body, spread, ok, ranged = v, 0, True, False
        p = v.find("+-")
        if p > 0:
            body = v[:p]; tail = v[p + 2:]
            if not is_number(tail) or "." in tail:
                ok = False
            else:
                spread = int(tail)
            ranged = True
        c = None
        if ok and body.lower() in COLOURS:
            c = list(COLOURS[body.lower()])
        elif ok and len(body) == 7 and body[0] == "#" and re.fullmatch(r"[0-9a-fA-F]{6}", body[1:]):
            c = [int(body[1 + 2 * i:3 + 2 * i], 16) for i in range(3)]
        elif ok:
            parts = body.split(",")
            if len(parts) == 3 and all(q and is_number(q) and "." not in q and 0 <= int(q) <= 255 for q in parts):
                c = [int(q) for q in parts]
        if c is None:
            self.err("%s=%s is not a colour (write #FF7A1C, or 255,122,28, or a name: %s)" % (key, v, " ".join(COLOURS)))
            return (0, 0, 0), False, False
        if ranged and not range_ok:
            self.err("%s=%s: a range goes on a vary line" % (key, v)); ranged = False
        if ranged:
            for i in range(3):
                c[i] = c[i] + int(math.floor(spread * (2.0 * self.draw(dline, dword * 4 + i) - 1.0) + 0.5))
                c[i] = max(0, min(255, c[i]))
        return tuple(c), True, ranged

    def pair(self, key, v):
        p = v.find(",")
        if p > 0 and is_number(v[:p]) and is_number(v[p + 1:]):
            return float(v[:p]), float(v[p + 1:])
        self.err("%s=%s: write two numbers with a comma between them" % (key, v))
        return None

    # ---- the two passes ------------------------------------------------------------------------------------------
    def read(self, path):
        w = self.w
        for pas in (1, 2):
            if not self.read_pass(path, pas):
                return
        for v in self.vary:
            if not v["used"] and v["name"] in ("robot", "camera", "sonar", "floor", "light"):
                self.file, self.line, self.cur_fidx = v["fname"], v["line"], v["fidx"]
                self.toks = [v["name"]]
                self.parse_line()
        enames = []                                       # the events' names (name=, or event1, event2, ...): vary go at_s=
        for i, (_, line) in enumerate(self.w.events):
            n = [t[5:] for t in line.split() if t.startswith("name=")]
            enames.append(n[0] if n else "event%d" % (i + 1))
        for v in self.vary:
            if not v["used"] and v["name"] in enames:
                v["used"] = True
                if v["key"] != "at_s":
                    self.err("vary %s %s=: an event's vary line takes at_s= only" % (v["name"], v["key"]), v["fname"], v["line"])
        for v in self.vary:
            if not v["used"]:
                self.err('%s %s: nothing in the file is called "%s"' % ("set" if v["set"] else "vary", v["name"], v["name"]), v["fname"], v["line"])
        if not w.errors:
            self.check_goals()

    def read_pass(self, path, pas):
        if not os.path.exists(path):
            self.err('cannot open the world file "%s"' % path, path, 0)
            return False
        stack = [[open(path), path, 0, self._fi(path)]]
        while stack:
            top = stack[-1]
            self.file, self.cur_fidx = top[1], top[3]
            raw = top[0].readline()
            if raw == "":
                top[0].close()
                self.line = top[2]
                if self.rep_pending and pas == 2:
                    self.err("a repeat line at the end of the file: it repeats the line after it"); self.rep_pending = False; self.rep_n = 0
                stack.pop()
                continue
            top[2] += 1
            self.line = top[2]
            self.toks = self.split(raw)
            if not self.toks:
                continue
            kw = self.toks[0].lower()
            if kw == "include":
                if self.rep_pending and pas == 2:
                    self.err("repeat goes on the line before a thing's line, not before an include"); self.rep_pending = False
                if len(self.toks) != 2:
                    self.err("write an include line as: include other.world"); continue
                if len(stack) >= 8:
                    self.err("include %s: files include each other more than 8 deep" % self.toks[1]); continue
                inc = self.toks[1] if self.toks[1].startswith("/") else os.path.join(os.path.dirname(top[1]), self.toks[1])
                if not os.path.exists(inc):
                    if pas == 2:
                        self.err("include %s: cannot open %s" % (self.toks[1], inc))
                    continue
                stack.append([open(inc), inc, 0, self._fi(inc)])
                continue
            if kw == "repeat":
                if pas != 2:
                    continue
                if self.rep_pending:
                    self.err("two repeat lines in a row")
                self.rep_pending = False; self.rep_n = 0; d = [0.0, 0.0, 0.0]
                t1 = self.toks[1] if len(self.toks) > 1 else ""
                if not (is_number(t1) and "." not in t1 and 1 <= int(t1) <= 1000):
                    self.err("write a repeat line as: repeat N dx_m=.. dy_m=.. (N from 1 to 1000)"); continue
                for t in self.toks[2:]:
                    k, _, v = t.partition("=")
                    if not is_number(v) or k not in ("dx_m", "dy_m", "dheading_deg"):
                        self.err('"%s": a repeat line takes dx_m=, dy_m= and dheading_deg=' % t); continue
                    d[("dx_m", "dy_m", "dheading_deg").index(k)] = float(v)
                self.rep_n, self.rep_d, self.rep_pending = int(t1), tuple(d), True
                continue
            if kw in ("expect", "event"):
                if pas == 2:
                    if self.rep_pending:
                        self.err("repeat goes on the line before a thing's line, not before an %s line" % kw); self.rep_pending = False
                    (self.w.expects if kw == "expect" else self.w.events).append((self.line, " ".join(self.toks[1:])))
                    self.parse_expect() if kw == "expect" else self.parse_event()
                continue
            if kw == "set":
                if pas == 1:
                    self.parse_vary(True)
                elif self.rep_pending:
                    self.err("repeat goes on the line before a thing's line, not before a set line"); self.rep_pending = False; self.rep_n = 0
                continue
            if kw == "vary":
                if pas == 1:
                    self.parse_vary()
                elif self.rep_pending:
                    self.err("repeat goes on the line before a thing's line, not before a vary line"); self.rep_pending = False; self.rep_n = 0
                continue
            if pas != 2:
                continue
            if self.rep_pending:
                self.rep_pending = False
                for i in range(self.rep_n):
                    self.rep_i = i
                    self.toks = self.split(raw)
                    n_err = len(self.w.errors)
                    self.parse_line()
                    if len(self.w.errors) > n_err:
                        break
                self.rep_i = 0; self.rep_n = 0; self.rep_d = (0.0, 0.0, 0.0)
            else:
                self.parse_line()
        return True

    def _fi(self, f):
        if f not in self.fidx:
            self.fidx[f] = self.nfiles; self.nfiles += 1
        return self.fidx[f]

    def parse_vary(self, is_set=False):
        t = self.toks
        if len(t) < 3 or "=" in t[1]:
            self.err("write a vary line as: vary <name> key=range ..."); return
        for i in range(2, len(t)):
            k, eq, v = t[i].partition("=")
            if not eq or not k or not v:
                self.err('"%s": write each range as key=range' % t[i]); continue
            if not is_set and "+-" not in v and ".." not in v:
                self.err("vary %s %s: a vary line gives a range: lo..hi, or +-n" % (t[1], t[i])); continue
            self.vary.append(dict(name=t[1], key=k, val=v, line=self.line, word=i, fidx=self.cur_fidx, fname=self.file, used=False, set=is_set))

    # ---- expect and event lines: tb/robot_world.sv's parse_expect(), parse_event() and check_goals() -------------
    GOALS = ("stop_within_m", "never_touch", "visit", "contact", "collected", "follow", "map_within_m", "react_within_s")

    def plain(self, key, v):
        if is_number(v):
            return float(v)
        self.err("%s=%s is not a number (write it like 0.45)" % (key, v))
        return 0.0

    def parse_expect(self):
        kind = name = lst = via = avoid = goal = ""; v1 = -1.0; v3 = -1.0
        for tok in self.toks[1:]:
            key, eq, v = tok.partition("=")
            if not eq or not key or not v:
                self.err('"%s": write each part of an expect line as key=value' % tok); continue
            if key in self.GOALS:                         # one goal per expect line
                if goal:
                    self.err("one goal per expect line: %s= and %s= are two goals; put each on its own expect line" % (goal, key)); continue
                goal = key
            if key == "stop_within_m": kind = "stop"; v1 = self.plain(key, v)
            elif key == "of": name = v
            elif key in ("min_m", "by_s", "within_m", "count"): self.plain(key, v)
            elif key == "never_touch": kind = "never_touch"; name = v
            elif key == "visit": kind = "visit"; lst = v
            elif key == "avoid": avoid = v
            elif key == "in_order": pass
            elif key == "contact": kind = "contact"; name = v
            elif key == "through": via = v
            elif key == "collected": kind = "collected"; name = v
            elif key == "follow": kind = "follow"; name = v
            elif key == "between_m":
                a, dots, b = v.partition("..")
                if not (a and dots and is_number(a) and is_number(b)):
                    self.err("between_m=%s: write the band as lo..hi in metres, like between_m=0.6..1.2" % v)
                else: v1 = float(a)
            elif key == "for_pct": v3 = self.plain(key, v)
            elif key == "map_within_m": kind = "map"; v1 = self.plain(key, v)
            elif key == "max_s": self.plain(key, v); self.max_s = True
            elif key == "run_to_end": self.to_end = self.to_end or v == "1"
            elif key == "react_within_s": kind = "react"; v1 = self.plain(key, v)
            elif key == "after": name = v
            else:
                self.err('an expect line has no "%s"; it takes stop_within_m= (of=, min_m=, by_s=), never_touch=, visit= (within_m=, '
                         'in_order=1, avoid=), avoid=, contact= (through=), collected= (count=), follow= (between_m=, for_pct=), '
                         'map_within_m= (of=), react_within_s= (after=), max_s= and run_to_end=1' % key)
        if not kind and not avoid and not self.max_s and not self.to_end:
            self.err("an expect line says what the robot must do: stop_within_m=, never_touch=, visit=, avoid=, contact=, collected=, follow=, map_within_m= or max_s="); return
        if kind == "react" and not name:
            self.err("react_within_s needs after=<an event's name>: the event the design reacts to")
        if kind in ("stop", "map") and not name:
            self.err("%s needs of=<name>: of what" % ("stop_within_m" if kind == "stop" else "map_within_m"))
        if kind == "follow" and (v1 < 0.0 or v3 < 0.0):
            self.err("follow= needs between_m=lo..hi and for_pct=N (the share of the time in the band)")
        if kind:
            self.goals.append(dict(kind=kind, name=name, list=lst, via=via, file=self.file, line=self.line))
        if avoid:
            self.goals.append(dict(kind="avoid", name="", list=avoid, via="", file=self.file, line=self.line))

    def parse_event(self):
        t = self.toks
        ename = "event%d" % (len(self.evts) + 1)
        for tok in t[1:]:
            if tok.startswith("name="): ename = tok[5:]
        for vv in self.vary:
            if vv["name"] == ename:
                vv["used"] = True
                if vv["key"] != "at_s":
                    self.err("vary %s %s=: an event's vary line takes at_s= only" % (ename, vv["key"]), vv["fname"], vv["line"])
        act = target = near = var = ""; at = -1.0
        for i in range(1, len(t)):
            key, eq, v = t[i].partition("=")
            if not eq or not key:
                if act and not target: target = t[i]; continue          # do=release <name>
                self.err('"%s": write each part of an event line as key=value' % t[i]); continue
            if key == "name": continue
            if key == "at_s":                            # a vary line can give a range for it (with a seed), a set line a value
                varied, dline, dword = False, self.line, i
                if self.seed != 0:
                    for vv in self.vary:
                        if not vv["set"] and vv["name"] == ename and vv["key"] == "at_s":
                            v = v + vv["val"] if vv["val"].startswith("+-") else vv["val"]
                            varied, dline, dword = True, vv["line"] + 1000000 * vv["fidx"], vv["word"]
                for vv in self.vary:
                    if vv["set"] and vv["name"] == ename and vv["key"] == "at_s":
                        v, varied = vv["val"], False
                val, ok, ranged = self.number(key, v, varied, dline, dword)
                at = val
                if ranged:
                    self.w.sampled.append("%s:at_s=%.4g" % (ename, val))
            elif key == "when":
                op = ">" if ">" in v else "<"
                var, _, num = v.partition(op)
                if var not in ("robot_x_m", "robot_y_m", "robot_heading_deg") or not is_number(num):
                    self.err("when=%s: write when=robot_x_m>1.0 (or robot_y_m, robot_heading_deg; > or <)" % v); var = "?"
            elif key == "near": near = v
            elif key == "within_m": self.plain(key, v)
            elif key == "release": act, target = "release", v
            elif key in ("show", "hide"): act, target = key, v
            elif key == "do":
                if v == "release": act = "release"
                else: self.err("do=%s: an event can release a ball or a walker (release=<name>)" % v)
            else:
                self.err('an event line has no "%s"; it takes name=, at_s=, when=, near= (within_m=), release=, show= and hide=' % key)
        if not act or not target:
            self.err("an event line says what happens: release=<name> (a ball or a walker, which then waits for it), show=<name> or hide=<name>")
        if any(e["name"] == ename for e in self.evts):
            self.err('two events are called "%s"' % ename)
        if at < 0.0 and not var and not near:
            self.err("an event line says when: at_s=4, when=robot_x_m>1.0, or near=<name> within_m=0.5")
        self.evts.append(dict(name=ename, act=act, target=target, near=near, file=self.file, line=self.line))

    def check_goals(self):
        w = self.w
        places = set(w.places); patches = set(n for n in w.patch_names if n); gates = set(g[0] for g in w.gates)
        events = set(e["name"] for e in self.evts)
        for g in self.goals:
            self.file, self.line = g["file"], g["line"]
            if g["kind"] in ("stop", "contact", "follow") and w.find(g["name"]) < 0:
                self.err('expect: nothing in the world is called "%s"' % g["name"])
            if g["kind"] == "contact" and g["via"] and g["via"] not in gates:
                self.err('expect contact=... through=%s: no gate line is called "%s"' % (g["via"], g["via"]))
            if g["kind"] in ("visit", "avoid"):
                names = [n for n in g["list"].split(",") if n]
                if len(names) > 30:
                    self.err("expect: at most 30 places in one visit= or avoid=")
                for n in names:
                    if n not in places and w.find(n) < 0:
                        self.err('expect %s: nothing in the world (a thing, a bay or a patch) is called "%s"' % (g["kind"], n))
            if g["kind"] == "react" and g["name"] not in events:
                self.err('expect react_within_s ... after=%s: no event line is called "%s" (name= on the event line)' % (g["name"], g["name"]))
        for e in self.evts:
            self.file, self.line = e["file"], e["line"]
            k = w.find(e["target"])
            if e["act"] in ("show", "hide"):
                if k < 0 and e["target"] not in patches:
                    self.err("event %s=%s: nothing in the world (a thing or a patch) is called that" % (e["act"], e["target"]))
            elif k < 0:
                self.err('event: nothing in the world is called "%s"' % e["target"])
            else:
                o = w.objects[k]
                if not (o.get("walker") or (o["kind"] == "ball" and (o.get("speed", 0.0) != 0.0 or o.get("up", 0.0) != 0.0))):
                    self.err("event release=%s: only a ball with speed_mps (or up_mps) or a walker can be released" % e["target"])
            if e["near"] and w.find(e["near"]) < 0 and e["near"] not in places:
                self.err("event near=%s: nothing in the world is called that" % e["near"])

    def parse_line(self):
        w = self.w; t = self.toks
        kind = t[0].lower()
        if kind not in KEYS:
            self.err('"%s": a line starts with robot, camera, sonar, floor, light, ball, cylinder, walker, tape, line, path, patch, bay, wall, room, box, card, gate, vary, set, expect, event, repeat or include' % t[0])
            return
        named = kind in NAMED
        if kind == "gate" and not any(tok.startswith("name=") for tok in t[1:]):
            self.err("a gate needs a name (expect contact=... through=<name> uses it)")
        base = ""; trig = echo = -1
        for tok in t[1:]:
            if tok.startswith("name="): base = tok[5:]
            if kind == "sonar" and tok.startswith("trig=") and len(tok) > 5 and tok[5:].lstrip("-").isdigit(): trig = int(tok[5:])
            if kind == "sonar" and tok.startswith("echo=") and len(tok) > 5 and tok[5:].lstrip("-").isdigit(): echo = int(tok[5:])
        slot = 0
        if kind == "sonar":
            if trig == 27 or echo == 29 or base in ("", "sonar", "front", w.sonars[0]["name"]):
                slot = 0
            elif any(s["name"] == base for s in w.sonars):
                self.err('there is already an ultrasonic sensor called "%s"' % base); return
            elif len(w.sonars) >= 3:
                self.err("at most three ultrasonic sensors (the Robot Adaptor Board has three sensor headers)"); return
            else:
                slot = len(w.sonars)
            if trig < 0:
                trig = w.sonars[0]["trig"] if slot == 0 else (35 if all(s["trig"] != 35 for s in w.sonars) else 30)
            if echo < 0:
                echo = {27: 29, 35: 34, 30: 32}.get(trig, -1)
            if base == "":
                base = "sonar"
        name = "%s_%d" % (base, self.rep_i + 1) if (self.rep_n > 1 and base) else base
        who = name if (named or kind == "sonar") else kind
        wbase = base if (named or kind == "sonar") else kind
        if kind == "sonar" and slot == 0 and base == "sonar":
            name = w.sonars[0]["name"]
        cur_line = self.line
        if wbase:
            for v in self.vary:
                if v["name"] != wbase:
                    continue
                v["used"] = True
                has_key = any(tok.startswith(v["key"] + "=") for tok in t[1:])
                if v["key"] not in KEYS[kind]:
                    self.err('vary %s: a %s has no "%s"' % (wbase, kind, v["key"]), v["fname"], v["line"])
                elif v["key"] in NO_RANGE:
                    self.err("vary %s %s=%s: %s cannot vary" % (wbase, v["key"], v["val"], v["key"]), v["fname"], v["line"])
                elif not v["set"] and not has_key and v["val"].startswith("+-"):
                    self.err("vary %s %s=%s: +-n is round the value on the %s line, which gives none" % (wbase, v["key"], v["val"], kind), v["fname"], v["line"])
                elif not has_key and (self.seed != 0 or v["set"]):
                    t.append(v["key"] + "=" + v["val"])
        vals = {}; got = []; sampled = []
        rgb = band = bar = None
        for i in range(1, len(t)):
            k, eq, v = t[i].partition("=")
            if not eq or not k or not v:
                self.err('"%s": write each value as key=value, with no spaces round the =' % t[i]); continue
            if k not in KEYS[kind]:
                hint = ""
                if k == "color": hint = " (it is spelt colour here)"
                for u in ("_m", "_mm", "_deg", "_s", "_mps", "_mps2"):
                    if k + u in KEYS[kind]: hint = " (did you mean %s%s? The unit is part of the name)" % (k, u); break
                self.err('a %s has no "%s"%s; it takes: %s' % (kind, k, hint, " ".join(KEYS[kind]))); continue
            if k in got:
                self.err("%s is given twice" % k); continue
            got.append(k)
            varied, dline, dword = False, cur_line, i
            if self.seed != 0 and wbase:
                for vv in self.vary:
                    if not vv["set"] and vv["name"] == wbase and vv["key"] == k and k not in NO_RANGE:
                        v = v + vv["val"] if vv["val"].startswith("+-") else vv["val"]
                        varied, dline, dword = True, vv["line"] + 1000000 * vv["fidx"], vv["word"] + 1000 * self.rep_i
            if wbase:
                for vv in self.vary:
                    if vv["set"] and vv["name"] == wbase and vv["key"] == k:
                        v, varied = vv["val"], False
            if k == "name" or (kind == "sonar" and k in ("trig", "echo")):
                if k == "name" and not re.fullmatch(r"[A-Za-z0-9_-]+", v):
                    self.err("name=%s: a name is letters, digits, _ and - only" % v)
                elif k == "trig" and v not in ("27", "30", "35"):
                    self.err("trig=%s: a sensor's TRIG is GPIO_1[27] (J3), [35] (J4 on the 2026 board) or [30]: write trig=27, 35 or 30" % v)
                elif k == "echo" and v not in ("29", "32", "34"):
                    self.err("echo=%s: a sensor's ECHO is GPIO_1[29] (J3), [34] (J4 on the 2026 board) or [32]: write echo=29, 34 or 32" % v)
                continue
            if k in ("colour", "band_colour", "bar_colour", "tint", "grout_colour"):
                c, ok, ranged = self.colour(k, v, varied, dline, dword)
                if ok:
                    if k in ("colour", "tint"): rgb = c
                    elif k in ("band_colour", "grout_colour"): band = c
                    else: bar = c
                    if ranged: sampled.append("%s=#%02X%02X%02X" % ((k,) + c))
                continue
            if k in ("path_m", "points_m", "bars", "open"):
                if k == "bars" and not re.fullmatch(r"[01]+", v):
                    self.err("bars=%s: write the bars from the left as 1 (a bar) and 0 (a gap), like bars=1011001" % v)
                if k == "open" and v not in ("front", "none"):
                    self.err("open=%s: a bay is open at the front (open=front) or closed all round (open=none)" % v)
                vals[k] = v; continue
            if k in ("band_mm", "capture_mm", "bin_mm"):
                pr = self.pair(k, v)
                if pr: vals[k] = pr
                continue
            if k in ("echo", "loop", "grid"):
                if v not in ("0", "1"):
                    self.err("%s=%s: write 1 (yes) or 0 (no)" % (k, v)); continue
                vals[k] = v == "1"; continue
            if varied and "+-" not in v and ".." not in v:
                self.err("vary %s %s=%s is not a range" % (wbase, k, v)); varied = False
            val, ok, ranged = self.number(k, v, varied, dline, dword)
            if not ok:
                continue
            if self.rep_i > 0:
                if k in ("x_m", "x0_m", "x1_m"): val += self.rep_d[0] * self.rep_i
                elif k in ("y_m", "y0_m", "y1_m"): val += self.rep_d[1] * self.rep_i
                elif k in ("heading_deg", "facing_deg"): val += self.rep_d[2] * self.rep_i
            if ranged:                                    # the value used, after a repeated copy's offset
                sampled.append("%s=%d" % (k, math.floor(val + 0.5)) if k == "deadband" else "%s=%.4g" % (k, val))
            vals[k] = val
        G = lambda k, d: vals.get(k, d)
        n_before = len(w.errors)
        if kind in ("ball", "cylinder", "walker", "box", "card", "patch", "bay") and not ("x_m" in got and "y_m" in got):
            self.err("a %s needs x_m and y_m (where it is, in metres)" % kind)
        if kind in ("tape", "wall", "room", "gate") and not all(k in got for k in ("x0_m", "y0_m", "x1_m", "y1_m")):
            self.err("a %s needs x0_m, y0_m, x1_m and y1_m" % kind)
        if kind == "room" and got and (G("x0_m", 0) == G("x1_m", 0) or G("y0_m", 0) == G("y1_m", 0)):
            self.err("a room's two corners must differ in both x and y")
        if kind == "walker" and "path_m" not in vals:
            self.err("a walker needs path_m: the waypoints it walks to, like path_m=2.0,0;2.0,1.5")
        if kind in ("line", "path") and "points_m" not in vals:
            self.err("a %s needs points_m: the points it goes through, like points_m=0,0;1,0;1.5,0.5" % kind)
        if kind in ("ball", "cylinder", "walker") and not name:
            self.err("a %s needs a name (name=...), for the narration and for vary lines" % kind)
        for k in ("diameter_mm", "height_mm"):
            if k in vals and vals[k] <= 0.0: self.err("a diameter or a height must be more than 0")
        for k in ("length_mm", "thickness_mm", "depth_mm", "line_mm"):
            if k in vals and vals[k] <= 0.0: self.err("a length, width, thickness or depth must be more than 0")
        if kind not in ("tape",) and "width_mm" in vals and vals["width_mm"] <= 0.0:
            self.err("a length, width, thickness or depth must be more than 0")
        if not 0.0 <= G("bounce", 0.85) <= 1.0:
            self.err("bounce: the share of its speed a ball keeps in a bounce is 0 to 1")
        if kind != "sonar" and name and w.find(name) >= 0:
            self.err('there is already something called "%s"' % name)
        if kind == "sonar" and trig in (27, 30, 35) and (echo < 0 or any(j != slot and (s["trig"] == trig or s["echo"] == echo) for j, s in enumerate(w.sonars))):
            self.err("trig=%d echo=%d: another ultrasonic sensor has one of these pins" % (trig, echo))
        pts = []
        if "points_m" in vals:
            for q in vals["points_m"].split(";"):
                if q:
                    pr = self.pair("points_m", q)
                    if pr: pts.append((pr[0] + self.rep_d[0] * self.rep_i, pr[1] + self.rep_d[1] * self.rep_i))
            if len(pts) < 2: self.err("a line needs at least two points")
        if sampled:
            w.sampled.append("%s:%s" % (who, " ".join(sampled)))
        if w.errors:
            return
        if not name and named:
            name = "room" if (kind == "room" and w.find("room_north") < 0) else "%s%d" % (kind, self.n_auto)
            self.n_auto += 1
        self.make(kind, name, vals, got, rgb, band, bar, pts, slot, trig, echo, base)

    def make(self, kind, name, vals, got, rgb, band, bar, pts, slot, trig, echo, base):
        w = self.w; G = lambda k, d: vals.get(k, d)
        x, y = G("x_m", 0.0), G("y_m", 0.0)
        if kind == "robot":
            w.robot.update(x=x, y=y, heading_deg=G("heading_deg", 0.0), given=True)
            if "length_mm" in vals: w.robot["length"] = vals["length_mm"] / 1000.0
            if "width_mm" in vals: w.robot["width"] = vals["width_mm"] / 1000.0
            if "height_mm" in vals: w.robot["height"] = vals["height_mm"] / 1000.0
            for k in ("v_per_pwm_mmps", "deadband", "track_m", "tau_s", "latency_s"):
                if k in vals: w.chassis[k] = vals[k]
            if "capture_mm" in vals: w.capture = (vals["capture_mm"][0] / 1000.0, vals["capture_mm"][1] / 1000.0)
            if "bin_mm" in vals: w.bin = (vals["bin_mm"][0] / 1000.0, vals["bin_mm"][1] / 1000.0, G("bin_height_m", -1.0), G("bin_fwd_m", None))
        elif kind == "light":
            w.light = (G("gain", 1.0), rgb or (255, 255, 255))
        elif kind == "gate":
            w.gates.append((name, vals["x0_m"], vals["y0_m"], vals["x1_m"], vals["y1_m"]))
        elif kind == "camera":
            c = w.camera
            c.update(height=G("height_m", c["height"]), pitch_deg=G("pitch_deg", c["pitch_deg"]), hfov_deg=G("hfov_deg", c["hfov_deg"]), fwd=G("fwd_m", c["fwd"]))
        elif kind == "sonar":
            if slot == 0:
                s = w.sonars[0]
                if "height_m" in vals: s["height"] = vals["height_m"]
                if "fwd_m" in vals: s["fwd"] = vals["fwd_m"]
                if "half_deg" in vals: s["half_deg"] = vals["half_deg"]
                s.update(left=G("left_m", 0.0), angle_deg=G("angle_deg", 0.0), trig=trig, echo=echo, noise_mm=G("noise_mm", 0.0), dropout=G("dropout", 0.0), max_incidence_deg=G("max_incidence_deg", 45.0))
                if base != "sonar": s["name"] = name
                if base != "sonar" or s["left"] != 0.0 or s["angle_deg"] != 0.0 or trig != 27: w.sonar_moved = True
            else:
                w.sonars.append(dict(name=name, fwd=G("fwd_m", 0.10), left=G("left_m", 0.0), angle_deg=G("angle_deg", 0.0),
                                     half_deg=G("half_deg", 15.0), height=G("height_m", 0.10), trig=trig, echo=echo,
                                     noise_mm=G("noise_mm", 0.0), dropout=G("dropout", 0.0), max_incidence_deg=G("max_incidence_deg", 45.0)))
        elif kind == "floor":
            if rgb:
                w.floor = rgb; w.horizon = mix_rgb(rgb, (255, 255, 255), 0.2); w.grid_rgb = scale_rgb(rgb, 0.76)
            w.grid = G("grid", True)
            if "tile_mm" in vals: w.grid_step = vals["tile_mm"] / 1000.0
            if "grout_mm" in vals or "tile_mm" in vals: w.grid_half = G("grout_mm", 12.0) / 2000.0 / w.grid_step
            if band: w.grid_rgb = band
        elif kind == "tape":
            add_tape(w, vals["x0_m"], vals["y0_m"], vals["x1_m"], vals["y1_m"], G("width_mm", 50.0) / 1000.0, rgb or (0xE0, 0xE0, 0xD8))
        elif kind in ("line", "path"):
            add_line(w, pts, G("width_mm", 19.0) / 1000.0, rgb or (0x14, 0x14, 0x14), G("loop", False))
        elif kind == "patch":
            w.places.append(name); w.patch_names.append(name)
            if "diameter_mm" in vals:
                w.patches.append(("disc", x, y, vals["diameter_mm"] / 2000.0, rgb or (0x30, 0xA0, 0x40)))
            else:
                w.patches.append(("rect", x, y, G("length_mm", 200.0) / 1000.0, G("width_mm", 200.0) / 1000.0, G("heading_deg", 0.0) * DEG, rgb or (0x30, 0xA0, 0x40)))
        elif kind == "bay":
            w.places.append(name)
            add_bay(w, x, y, G("heading_deg", 0.0) * DEG, G("depth_mm", 400.0) / 1000.0, G("width_mm", 350.0) / 1000.0, G("line_mm", 19.0) / 1000.0,
                    rgb or (0xE8, 0xE8, 0xE0), G("open", "front") == "front")
        elif kind == "wall":
            add_wall(w, vals["x0_m"], vals["y0_m"], vals["x1_m"], vals["y1_m"], G("height_mm", 500.0) / 1000.0, G("thickness_mm", 20.0) / 1000.0,
                     rgb or (0xB8, 0xB4, 0xAC), name)["echo"] = G("echo", True)
        elif kind == "room":
            x0, x1 = sorted((vals["x0_m"], vals["x1_m"])); y0, y1 = sorted((vals["y0_m"], vals["y1_m"]))
            for o in add_room(w, x0, y0, x1, y1, G("height_mm", 500.0) / 1000.0, G("thickness_mm", 20.0) / 1000.0, rgb or (0xC8, 0xC4, 0xBA), name):
                o["echo"] = G("echo", True)
        elif kind == "box":
            add_block(w, "box", x, y, G("length_mm", 300.0) / 1000.0, G("width_mm", 300.0) / 1000.0, 0.0, G("height_mm", 300.0) / 1000.0,
                      G("heading_deg", 0.0) * DEG, rgb or (0x8C, 0x6E, 0x4A), name)["echo"] = G("echo", True)
        elif kind == "card":
            add_card(w, x, y, G("width_mm", 210.0) / 1000.0, G("height_mm", 297.0) / 1000.0, max(0.0, G("above_mm", 0.0)) / 1000.0,
                     G("facing_deg", 180.0) * DEG, rgb or (0xF4, 0xF4, 0xF0), vals.get("bars", ""), bar or (0x14, 0x14, 0x14), name)["echo"] = G("echo", True)
        elif kind == "ball":
            d = G("diameter_mm", 40.0) / 1000.0
            w.objects.append(dict(kind="ball", name=name, x=x, y=y, z=G("height_m", 0.0) + d / 2, r=d / 2, top=d, rgb=rgb or (0xFF, 0x7A, 0x1C),
                                  echo=G("echo", True), speed=G("speed_mps", 0.0), heading_deg=G("heading_deg", 0.0), up=G("up_mps", 0.0),
                                  start=G("start_s", 0.0), decel=G("roll_decel_mps2", 0.03), bounce=G("bounce", 0.85)))
        elif kind in ("cylinder", "walker"):
            o = dict(kind="cyl", name=name, x=x, y=y, z=0.0, rgb=rgb or ((0xD0, 0x20, 0x20) if kind == "cylinder" else (0x40, 0x48, 0x50)),
                     echo=G("echo", True), band=None)
            o["r"] = G("diameter_mm", 120.0 if kind == "cylinder" else 300.0) / 2000.0
            o["top"] = G("height_mm", 300.0 if kind == "cylinder" else 1700.0) / 1000.0
            if "band_mm" in vals:
                lo, hi = vals["band_mm"]
                if lo / 1000.0 <= hi / 1000.0:
                    o["band"] = (lo / 1000.0, hi / 1000.0, band or o["rgb"])
            if kind == "walker":
                o["walker"] = True; o["speed"] = G("speed_mps", 0.0) if G("speed_mps", 0.0) > 0 else 0.3
                o["start"] = G("start_s", 0.0); o["pause"] = G("pause_s", 0.0); o["loop"] = G("loop", False)
                o["path"] = [(p[0] + self.rep_d[0] * self.rep_i, p[1] + self.rep_d[1] * self.rep_i)
                             for p in (self.pair("path_m", q) for q in vals["path_m"].split(";") if q) if p]
            w.objects.append(o)


def scale_rgb(c, k):
    return tuple(min(255, int(math.floor(v * k + 0.5))) for v in c)


def mix_rgb(a, b, w):
    return tuple(int(math.floor(a[i] * (1.0 - w) + b[i] * w + 0.5)) for i in range(3))


def add_tape(w, x0, y0, x1, y1, width, rgb):
    w.tapes.append((x0, y0, x1, y1, width, _rgb(rgb)))


def add_line(w, pts, width, rgb, loop):
    n = len(pts)
    for i in range(n - 1):
        add_tape(w, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], width, rgb)
    if loop and n > 2:
        add_tape(w, pts[-1][0], pts[-1][1], pts[0][0], pts[0][1], width, rgb)
    for i in (range(n) if loop else range(1, n - 1)):
        w.joints.append((pts[i][0], pts[i][1], width / 2.0, _rgb(rgb)))
    w.n_lines += 1


def add_bay(w, x, y, h, depth, width, line_w, rgb, open_front):
    c, s = math.cos(h), math.sin(h)
    hd, hw = depth / 2.0 - line_w / 2.0, width / 2.0 - line_w / 2.0
    fx, fy, bx, by = x + hd * c, y + hd * s, x - hd * c, y - hd * s
    add_tape(w, fx - hw * s, fy + hw * c, fx + hw * s, fy - hw * c, line_w, rgb)
    add_tape(w, bx - hw * s, by + hw * c, fx - hw * s, fy + hw * c, line_w, rgb)
    add_tape(w, bx + hw * s, by - hw * c, fx + hw * s, fy - hw * c, line_w, rgb)
    if not open_front:
        add_tape(w, bx - hw * s, by + hw * c, bx + hw * s, by - hw * c, line_w, rgb)
    w.n_bays += 1


def add_block(w, sub, x, y, length, width, z0, height, heading, rgb, name):
    o = dict(kind="block", sub=sub, name=name, x=x, y=y, z=0.0, r=math.sqrt(length * length + width * width) / 2.0, top=z0 + height,
             rgb=_rgb(rgb), echo=True, c=math.cos(heading), s=math.sin(heading), hl=length / 2.0, hw=width / 2.0, z0=z0, bars="",
             bar_rgb=(0x14, 0x14, 0x14))
    w.objects.append(o)
    return o


def add_wall(w, x0, y0, x1, y1, height, thick, rgb, name):
    return add_block(w, "wall", (x0 + x1) / 2.0, (y0 + y1) / 2.0, math.sqrt((x1 - x0) ** 2 + (y1 - y0) ** 2), thick, 0.0, height,
                     math.atan2(y1 - y0, x1 - x0), rgb, name)


def add_room(w, x0, y0, x1, y1, height, thick, rgb, name):
    h = thick / 2.0
    return [add_block(w, "wall", (x0 + x1) / 2.0, y1 + h, x1 - x0 + 2.0 * thick, thick, 0.0, height, 0.0, rgb, name + "_north"),
            add_block(w, "wall", (x0 + x1) / 2.0, y0 - h, x1 - x0 + 2.0 * thick, thick, 0.0, height, 0.0, rgb, name + "_south"),
            add_block(w, "wall", x1 + h, (y0 + y1) / 2.0, y1 - y0, thick, 0.0, height, PI / 2.0, rgb, name + "_east"),
            add_block(w, "wall", x0 - h, (y0 + y1) / 2.0, y1 - y0, thick, 0.0, height, PI / 2.0, rgb, name + "_west")]


def add_card(w, x, y, width, height, above, facing, rgb, bars, bar_rgb, name):
    o = add_block(w, "card", x, y, width, 0.005, above, height, facing + PI / 2.0, rgb, name)
    o["bars"] = bars; o["bar_rgb"] = _rgb(bar_rgb)
    return o


def load(path, seed=0):
    """Read a world file: a World (its .errors list says what is wrong, with the file and line)."""
    w = World()
    r = _Reader(w, seed)
    r.read(path)
    # a thing or patch that an event line shows is hidden until then: the preview (at the start) leaves it out
    w.hidden = [t[5:] for _, line in w.events for t in line.split() if t.startswith("show=")]
    if w.hidden:
        w.objects = [o for o in w.objects if o["name"] not in w.hidden]
        keep = [i for i, n in enumerate(w.patch_names) if n not in w.hidden]
        w.patches = [w.patches[i] for i in keep]; w.patch_names = [w.patch_names[i] for i in keep]
    return w


# ==================================================================================================================
#  Drawing: the camera's rays, as robot_world.sv's init_rays() and trace()
# ==================================================================================================================
def rays(w):
    cam = w.camera
    f_px = 320.0 / math.tan(cam["hfov_deg"] * DEG / 2.0)
    ph = cam["pitch_deg"] * DEG
    i = np.arange(SCENE_W); j = np.arange(SCENE_H)
    ax = (i + 0.5) * ARRAY_W / SCENE_W
    ay = (j + 0.5) * ARRAY_H / SCENE_H
    if cam["upside_down"]:
        xn = (cam["axis_col"] - ax) / f_px; yn = (cam["axis_row"] - ay) / f_px
    else:
        xn = (ax - cam["axis_col"]) / f_px; yn = (ay - cam["axis_row"]) / f_px
    XN, YN = np.meshgrid(xn, yn)
    rf = math.cos(ph) - YN * math.sin(ph)
    rl = -XN
    ru = -math.sin(ph) - YN * math.cos(ph)
    a2 = rf * rf + rl * rl
    az0 = np.arctan2(rl, rf) / DEG
    el = np.arctan2(ru, np.sqrt(a2)) / DEG
    with np.errstate(divide="ignore"):
        tfl = np.where(ru < 0.0, cam["height"] / -ru, -1.0)
    dfl = np.where(ru < 0.0, tfl * np.sqrt(a2), 0.0)
    return dict(rf=rf, rl=rl, ru=ru, a2=a2, az0=az0, el=el, tfl=tfl, dfl=dfl, f_px=f_px)


def _round(x):
    return np.floor(x + 0.5)


def _scale(rgb, k):
    """scale_rgb for arrays: rgb (3,) or (..., 3), k (...)"""
    return np.minimum(255.0, _round(np.asarray(rgb, float) * np.asarray(k, float)[..., None]))


def _mix(a, b, wgt):
    a = np.asarray(a, float); b = np.asarray(b, float); wgt = np.asarray(wgt, float)[..., None]
    return _round(a * (1.0 - wgt) + b * wgt)


BACK = [(0xA8, 0xB8, 0xC8), (0xC8, 0xC0, 0xA8), (0x98, 0xB0, 0xA0), (0xD0, 0xD0, 0xC8), (0x88, 0x98, 0xB0), (0xB8, 0xB0, 0x90),
        (0x90, 0xA8, 0xB8), (0xC0, 0xC8, 0xB8), (0xA0, 0xA0, 0x98), (0xB0, 0xB8, 0xD0), (0x88, 0xA0, 0x90), (0xC8, 0xC8, 0xD0)]


def _backdrop(az, el):
    out = np.zeros(az.shape + (3,))
    panel = np.floor(az / 10.0).astype(int); frac = az - 10.0 * panel
    pal = np.array(BACK, float)[(panel * 7) % 12]
    out[:] = pal
    win = (panel % 3 == 1) & (el > 6.0) & (el < 16.0) & (frac > 2.5) & (frac < 7.5)
    out[win] = (0xE8, 0xEE, 0xF2)
    out[el < 1.5] = (0x50, 0x4C, 0x48)
    out[(frac < 0.4) | (frac > 9.6)] = (0x40, 0x44, 0x48)
    out[(az < 0.75) | (az > 359.25)] = (0x10, 0x10, 0x10)
    ceil = el > 22.0
    if ceil.any():
        out[ceil] = _mix((0xB8, 0xC0, 0xC8), (0xD8, 0xDE, 0xE4), np.minimum(1.0, (el[ceil] - 22.0) / 20.0))
    return out


def _floor(w, x, y, d, balls):
    """floor_at(): tapes, a line's joints, patches, the grid, the fade; then the balls' shadows"""
    out = np.zeros(x.shape + (3,))
    done = np.zeros(x.shape, bool)
    for (x0, y0, x1, y1, tw, rgb) in w.tapes:
        lox, hix, loy, hiy = min(x0, x1) - tw, max(x0, x1) + tw, min(y0, y1) - tw, max(y0, y1) + tw
        m = ~done & (x >= lox) & (x <= hix) & (y >= loy) & (y <= hiy)
        if not m.any(): continue
        ux, uy = x1 - x0, y1 - y0; l2 = ux * ux + uy * uy
        t = ((x[m] - x0) * ux + (y[m] - y0) * uy) / l2 if l2 > 0 else np.zeros(m.sum())
        t = np.clip(t, 0.0, 1.0)
        qx = x[m] - (x0 + t * ux); qy = y[m] - (y0 + t * uy)
        hit = qx * qx + qy * qy <= tw * tw / 4.0
        idx = np.flatnonzero(m)[hit]
        out.reshape(-1, 3)[idx] = rgb; done.reshape(-1)[idx] = True
    for (jx, jy, jr, rgb) in w.joints:
        m = ~done & ((x - jx) ** 2 + (y - jy) ** 2 <= jr * jr)
        out[m] = rgb; done |= m
    for p in reversed(w.patches):
        if p[0] == "disc":
            _, px, py, r, rgb = p
            m = ~done & ((x - px) ** 2 + (y - py) ** 2 <= r * r)
        else:
            _, px, py, ln, wd, h, rgb = p
            c, s = math.cos(h), math.sin(h)
            u = (x - px) * c + (y - py) * s; v = -(x - px) * s + (y - py) * c
            m = ~done & (np.abs(u) <= ln / 2.0) & (np.abs(v) <= wd / 2.0)
        out[m] = rgb; done |= m
    rest = ~done
    fade = 1.0 / (1.0 + d / 2.0)
    st = w.grid_step
    gx = np.abs(x / st - np.floor(x / st + 0.5)); gy = np.abs(y / st - np.floor(y / st + 0.5))
    grid = rest & (w.grid & (d < 3.0)) & ((gx < w.grid_half) | (gy < w.grid_half))
    out[grid] = _mix(w.floor, w.grid_rgb, 0.6 * (1.0 - d[grid] / 3.0))
    plain = rest & ~grid
    out[plain] = _mix(w.floor, w.horizon, 1.0 - fade[plain])
    if balls:
        k = np.ones(x.shape)
        for b in balls:
            hb = max(0.0, b["z"] - b["r"])
            rs = b["r"] * (1.15 + 2.0 * hb / (hb + 0.5))
            q2 = (x - b["x"]) ** 2 + (y - b["y"]) ** 2
            m = q2 < rs * rs
            k[m] = k[m] * (1.0 - 0.6 * (1.0 - np.sqrt(q2[m]) / rs) * (0.25 / (0.25 + hb)))
        sh = k < 1.0
        out[sh] = np.minimum(255.0, _round(out[sh] * k[sh][:, None]))
    return out


def render(w, x, y, heading_deg, R=None):
    """What the camera's sensor sees from pose (x, y, heading_deg): SCENE_H x SCENE_W x 3 uint8, as robot_world.render()."""
    R = R or rays(w)
    heading = heading_deg * DEG
    c, s = math.cos(heading), math.sin(heading)
    px, py, pz = x + w.camera["fwd"] * c, y + w.camera["fwd"] * s, w.camera["height"]
    dx = R["rf"] * c - R["rl"] * s; dy = R["rf"] * s + R["rl"] * c; dz = R["ru"]; a = R["a2"]
    shp = dx.shape
    t_best = np.full(shp, 1.0e30); hit = np.full(shp, -1); kind = np.zeros(shp, int)   # kind: 1 cylinder side, 2 top, 3 ball, 4 block
    face = np.zeros(shp, int)
    for k, o in enumerate(w.objects):
        if o["kind"] == "ball":
            qx, qy, qz = px - o["x"], py - o["y"], pz - o["z"]
            aa = a + dz * dz
            b = qx * dx + qy * dy + qz * dz
            c0 = qx * qx + qy * qy + qz * qz - o["r"] ** 2
            if c0 <= 0.0: continue
            disc = b * b - aa * c0
            ok = disc >= 0.0
            t = np.where(ok, (-b - np.sqrt(np.maximum(disc, 0.0))) / aa, 1.0e31)
            m = ok & (t > 0.0) & (t < t_best)
            t_best[m] = t[m]; hit[m] = k; kind[m] = 3
        elif o["kind"] == "cyl":
            qx, qy = px - o["x"], py - o["y"]
            b = qx * dx + qy * dy
            c0 = qx * qx + qy * qy - o["r"] ** 2
            if c0 <= 0.0: continue
            disc = b * b - a * c0
            ok = (disc >= 0.0) & (a >= 1.0e-12)
            t = np.where(ok, (-b - np.sqrt(np.maximum(disc, 0.0))) / np.where(a > 0, a, 1.0), 1.0e31)
            m = ok & (t > 0.0) & (t < t_best)
            z = pz + t * dz
            side = m & (z >= 0.0) & (z <= o["top"])
            t_best[side] = t[side]; hit[side] = k; kind[side] = 1
            topm = m & ~side & (z > o["top"]) & (pz > o["top"]) & (dz < 0.0)
            if topm.any():
                tt = (o["top"] - pz) / np.where(dz != 0, dz, -1.0)
                hx = px + tt * dx - o["x"]; hy = py + tt * dy - o["y"]
                mm = topm & (tt > 0.0) & (tt < t_best) & (hx * hx + hy * hy <= o["r"] ** 2)
                t_best[mm] = tt[mm]; hit[mm] = k; kind[mm] = 2
        else:                                                    # a block: the slabs along it, across it, and up
            qx, qy = px - o["x"], py - o["y"]
            pu = qx * o["c"] + qy * o["s"]; pv = -qx * o["s"] + qy * o["c"]
            du = dx * o["c"] + dy * o["s"]; dv = -dx * o["s"] + dy * o["c"]
            t0 = np.full(shp, -1.0e30); t1 = np.full(shp, 1.0e30); f0 = np.zeros(shp, int); miss = np.zeros(shp, bool)
            for (p_, d_, h_, code) in ((pu, du, o["hl"], 1), (pv, dv, o["hw"], 2)):
                small = np.abs(d_) < 1.0e-12
                miss |= small & (abs(p_) > h_)
                with np.errstate(divide="ignore", invalid="ignore"):
                    ta = (-h_ - p_) / d_; tb = (h_ - p_) / d_
                lo = np.where(small, -1.0e30, np.minimum(ta, tb)); hi = np.where(small, 1.0e30, np.maximum(ta, tb))
                upd = lo > t0
                t0 = np.where(upd, lo, t0); f0 = np.where(upd, np.where(d_ > 0.0, -code, code), f0)
                t1 = np.minimum(t1, hi)
            small = np.abs(dz) < 1.0e-12
            miss |= small & ((pz < o["z0"]) | (pz > o["top"]))
            with np.errstate(divide="ignore", invalid="ignore"):
                ta = (o["z0"] - pz) / dz; tb = (o["top"] - pz) / dz
            lo = np.where(small, -1.0e30, np.minimum(ta, tb)); hi = np.where(small, 1.0e30, np.maximum(ta, tb))
            upd = lo > t0
            t0 = np.where(upd, lo, t0); f0 = np.where(upd, np.where(dz > 0.0, -3, 3), f0)
            t1 = np.minimum(t1, hi)
            m = ~miss & (t1 >= t0) & (t0 > 0.0) & (t0 < t_best)
            t_best[m] = t0[m]; hit[m] = k; kind[m] = 4; face[m] = f0[m]
    out = np.zeros(shp + (3,))
    tfl = R["tfl"]
    fl = (tfl > 0.0) & (tfl < t_best)
    if fl.any():
        balls = [o for o in w.objects if o["kind"] == "ball"]
        out[fl] = _floor(w, px + tfl[fl] * dx[fl], py + tfl[fl] * dy[fl], R["dfl"][fl], balls)
    obj = ~fl & (hit >= 0)
    LX, LY, LZ = -0.25, 0.15, 0.956
    for k, o in enumerate(w.objects):
        m = obj & (hit == k)
        if not m.any(): continue
        t = t_best[m]
        if o["kind"] == "ball":
            nx = (px + t * dx[m] - o["x"]) / o["r"]; ny = (py + t * dy[m] - o["y"]) / o["r"]; nz = (pz + t * dz[m] - o["z"]) / o["r"]
            out[m] = _scale(o["rgb"], 0.50 + 0.55 * np.maximum(0.0, nx * LX + ny * LY + nz * LZ))
        elif o["kind"] == "cyl":
            km = kind[m]
            hx = px + t * dx[m]; hy = py + t * dy[m]
            nx = (hx - o["x"]) / o["r"]; ny = (hy - o["y"]) / o["r"]
            shade = 0.70 + 0.30 * np.maximum(0.0, -(nx * dx[m] + ny * dy[m]) / np.sqrt(a[m]))
            z = pz + t * dz[m]
            col = np.tile(np.array(o["rgb"], float), (m.sum(), 1))
            if o.get("band"):
                inb = (z >= o["band"][0]) & (z <= o["band"][1])
                col[inb] = o["band"][2]
            res = np.minimum(255.0, _round(col * shade[:, None]))
            res[km == 2] = _scale(o["rgb"], np.full((km == 2).sum(), 1.05))
            out[m] = res
        else:
            f = face[m]
            nx = np.where(np.abs(f) == 1, f * o["c"], -(f // 2) * o["s"]); ny = np.where(np.abs(f) == 1, f * o["s"], (f // 2) * o["c"])
            shade = 0.70 + 0.30 * np.maximum(0.0, -(nx * dx[m] + ny * dy[m]) / np.sqrt(a[m]))
            shade = np.where(f == 3, 1.05, np.where(f == -3, 0.60, shade))
            col = np.tile(np.array(o["rgb"], float), (m.sum(), 1))
            if o["bars"]:
                nb = len(o["bars"])
                su = (px + t * dx[m] - o["x"]) * o["c"] + (py + t * dy[m] - o["y"]) * o["s"]
                ib = np.clip(np.floor((su + o["hl"]) / (2.0 * o["hl"]) * nb).astype(int), 0, nb - 1)
                isbar = (f == -2) & np.array([o["bars"][q] == "1" for q in ib], bool)
                col[isbar] = o["bar_rgb"]
            out[m] = np.minimum(255.0, _round(col * shade[:, None]))
    bd = ~fl & (hit < 0)
    if bd.any():
        t = R["az0"][bd] + heading_deg
        t = t - 360.0 * np.floor(t / 360.0)
        out[bd] = _backdrop(t, R["el"][bd])
    g, tint = w.light
    if g != 1.0 or tuple(tint) != (255, 255, 255):
        out = np.minimum(255.0, _round(out * g * np.array(tint, float) / 255.0))     # (c x gain) x tint / 255, as robot_world.sv
    return out.astype(np.uint8)


def design_view(scene):
    """The 640 x 480 picture a design receives from the course's camera code (window HSTART 160, VSTRT 11, mirror
    and flip on, as the camera model reads its scene), in RGB565's colours."""
    col = np.arange(640); row = np.arange(480)
    ax = np.clip(8 + 639 - col, 0, ARRAY_W - 1); ay = np.clip(480 - row, 0, ARRAY_H - 1)
    sx = ax * SCENE_W // ARRAY_W; sy = ay * SCENE_H // ARRAY_H
    v = scene[sy[:, None], sx[None, :]].astype(int)
    r, g, b = v[..., 0] >> 3, v[..., 1] >> 2, v[..., 2] >> 3
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], -1).astype(np.uint8)


def sonar_range_mm(w, k, x, y, heading_deg):
    """robot_world.sv's range_mm(): what ultrasonic sensor k (0-based) hears from pose (x, y, heading_deg), mm (-1: nothing)."""
    s = w.sonars[k]; h = heading_deg * DEG
    ax = h + s["angle_deg"] * DEG; half = s["half_deg"]
    sx = x + s["fwd"] * math.cos(h) - s["left"] * math.sin(h); sy = y + s["fwd"] * math.sin(h) + s["left"] * math.cos(h)
    best = 1.0e9
    for o in w.objects:
        if not o["echo"] or o["kind"] == "block": continue
        if o["kind"] == "ball":
            dz = o["z"] - s["height"]
            d = math.sqrt((o["x"] - sx) ** 2 + (o["y"] - sy) ** 2 + dz * dz)
            if d <= o["r"]: return 0
            ca = max(-1.0, min(1.0, ((o["x"] - sx) * math.cos(ax) + (o["y"] - sy) * math.sin(ax)) / d))
            if math.acos(ca) <= half * DEG + math.asin(o["r"] / d): best = min(best, d - o["r"])
            continue
        d = math.hypot(o["x"] - sx, o["y"] - sy)
        if d <= o["r"]: return 0
        b = (math.atan2(o["y"] - sy, o["x"] - sx) - ax + PI) % (2 * PI) - PI
        if abs(b) <= half * DEG + math.asin(o["r"] / d): best = min(best, d - o["r"])
    nr = max(1, int(math.ceil(2.0 * half - 1.0e-9)))
    for o in w.objects:
        if o["kind"] != "block" or not o["echo"]: continue
        qx, qy = sx - o["x"], sy - o["y"]
        pu, pv = qx * o["c"] + qy * o["s"], -qx * o["s"] + qy * o["c"]
        if abs(pu) <= o["hl"] and abs(pv) <= o["hw"]: return 0
        for j in range(nr + 1):
            ang = ax + (-half + 2.0 * half * j / nr) * DEG
            du = math.cos(ang) * o["c"] + math.sin(ang) * o["s"]; dv = -math.cos(ang) * o["s"] + math.sin(ang) * o["c"]
            t0, t1, miss, tu = -1.0e30, 1.0e30, False, -1.0e30
            for p_, d_, h_ in ((pu, du, o["hl"]), (pv, dv, o["hw"])):
                if abs(d_) < 1.0e-12:
                    if abs(p_) > h_: miss = True
                else:
                    ta, tb = sorted(((-h_ - p_) / d_, (h_ - p_) / d_)); t0 = max(t0, ta); t1 = min(t1, tb)
                if d_ is du: tu = t0                              # where it enters across the ends
            cos_inc = abs(du) if tu >= t0 else abs(dv)             # a flat face: heard within max_incidence_deg of square on
            if not miss and t1 >= t0 and t0 > 0.0 and cos_inc >= math.cos(s.get("max_incidence_deg", 45.0) * DEG) - 1.0e-12: best = min(best, t0)
    return -1 if best > SONAR_MAX_M else int(math.floor(best * 1000.0 + 0.5))


def warnings(w):
    """What a world check warns about (not mistakes: the file reads, but probably not as meant)."""
    out = []
    things = [(o["name"], o["rgb"]) for o in w.objects if not (o["kind"] == "block" and o["sub"] == "wall")]
    things += [("patch %s" % n, p[-1]) for n, p in zip(w.patch_names, w.patches)]
    seen = set()                                          # each pair of colours once; the same colour twice is meant
    for i in range(len(things)):
        for j in range(i + 1, len(things)):
            (a, ca), (b, cb) = things[i], things[j]
            if tuple(ca) == tuple(cb) or (tuple(ca), tuple(cb)) in seen:
                continue
            if max(abs(ca[k] - cb[k]) for k in range(3)) < 40:
                seen.add((tuple(ca), tuple(cb))); seen.add((tuple(cb), tuple(ca)))
                out.append('"%s" (#%02x%02x%02x) and "%s" (#%02x%02x%02x) are nearly the same colour: a colour test that finds one may take the other'
                           % ((a,) + tuple(ca) + (b,) + tuple(cb)))
    small = [(o["name"], o["rgb"]) for o in w.objects if o["kind"] != "block"] + things[len([o for o in w.objects if not (o["kind"] == "block" and o["sub"] == "wall")]):]
    for name, c in small:                                 # the things a design looks for (not walls, boxes and cards)
        if max(abs(c[k] - w.floor[k]) for k in range(3)) < 30:
            out.append('"%s" is nearly the floor\'s colour: the camera will hardly see it' % name)
    x, y, h = w.robot["x"], w.robot["y"], w.robot["heading_deg"] * DEG
    for o in w.objects:
        if o["kind"] == "block":
            u = (x - o["x"]) * o["c"] + (y - o["y"]) * o["s"]; v = -(x - o["x"]) * o["s"] + (y - o["y"]) * o["c"]
            if abs(u) <= o["hl"] + 0.15 and abs(v) <= o["hw"] + 0.15:
                out.append('the robot starts inside or touching the %s "%s"' % (o["sub"], o["name"]))
        elif math.hypot(o["x"] - x, o["y"] - y) < o["r"] + 0.15:
            out.append('the robot starts inside or touching "%s"' % o["name"])
    return out
