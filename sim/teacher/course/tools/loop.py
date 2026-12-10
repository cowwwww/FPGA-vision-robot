#!/usr/bin/env python3
"""loop.py -- the robot in the loop, in Python: your controller on the simulated robot, in a world file, in seconds.

    python3 tools/loop.py my.world --controller my_controller.py [--max_s 6] [--seed N] [--out folder]

Once per camera frame the loop draws what the robot's camera sees (tools/world_file.py: the picture the Verilog
simulation's camera model sends, pixel for pixel), hands it to your controller's step() a frame later, as a design
that reports a frame's result when the next frame starts gets it, and sends what step() returns to a Python copy of
the chassis model (tb/ugv02_model.sv) as a {"T":11,"L":..,"R":..} line. The chassis moves the robot, the world moves
its balls and walkers, and the next picture is drawn from where the robot is now. The same world files as the
Verilog simulation, the same outputs (path.csv, objects.csv, frames/ and sim.log, so tools/plot_world.py draws
path.png and mission.gif from them), and the world file's expect lines checked the same way. LOOP.md says more.

Your controller is a Python file with one function (tools/controller_template.py is one to start from):

    def step(picture, t_s, state):
        # picture: 480 x 640 x 3 numpy uint8, RGB, the picture as your design receives it (RGB565's colours)
        # t_s:     the time now (s): when the picture's result reaches your design
        # state:   a dict of your own, kept from one frame to the next (empty at the start)
        return left_pwm, right_pwm      # T:11 PWMs, -255 .. 255; or None to keep the last ones

    loop.channels63(picture) gives the 0..63 channels the course's colour finders test ({R5,0}, G6, {B5,0});
    loop.rgb565(picture) the 16-bit RGB565 words. Before each call the loop puts into state:
        state["sonar_mm"]   each ultrasonic sensor's reading now, by name ({"front": 812}; -1: no echo)
        state["frame"]      the picture's number, 1, 2, 3, ...
    and reads from it after the call, if you set them:
        state["ledr"]       an int: path.csv's ledr column (as LEDR in the Verilog run)
        state["probe"]      an int: an extra path.csv column, probe (as `define PROBE)
        state["report_mm"]  an (x_mm, y_mm) pair or a list of them: finds reported, for expect map_within_m

Options:
    --max_s S           how long the run lasts (default: the world's expect max_s=, else 3 s, as the workspace's
                        mission.svh)
    --seed N            draw the world file's vary lines, as +seed=N does
    --out DIR           where the outputs go (default loop_run/)
    --latency_frames N  the picture taken at the start of frame k reaches step() as frame k + N starts (default 1:
                        a design that reports a frame's result when the next frame starts, as the course's finders do)
    --send periodic     the course's chassis_drive.sv: the latest PWMs every --period_ms (default 50), whatever
                        happens in between (the default)
    --send on_change    a design that reacts at once: a new command as soon as step() changes the PWMs, and
                        the same one again every --period_ms
    --key0_ms MS        how long KEY0 is held at the start (default 20, as world_tb.sv); the camera's first whole
                        picture is 43.6 ms after its release, and the commands' period counts from it
    --pose X,Y,DEG      start here instead of the world file's robot line
    --target NAME       the thing path.csv's target columns measure (default: the one an expect line names)
    --frames_every N    save every Nth picture for mission.gif (default 4; 0 saves none)
    --no_plot           do not run tools/plot_world.py at the end
    --verbose           print the whole log, not only what matters

Needs numpy (and matplotlib and Pillow for the pictures, as plot_world.py does).
"""
import argparse, copy, heapq, importlib.util, math, os, subprocess, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import world_file as wf

PI, DEG = wf.PI, wf.DEG
NS = 1_000_000_000

# ---- the course's camera, as the camera model runs it with the course's register list (ov7670_config.sv): RGB565,
#      640 x 480, PCLK 20 MHz, 1568 PCLKs a line, 510 lines a frame: 25 frames a second
FRAME_NS = 1568 * 510 * 50                 # 39.984 ms
FRAME_START_NS = 3 * 1568 * 50             # VSYNC is high for 3 lines; ov7670_capture's frame_start is its fall
FIRST_FRAME_NS = 43_586_000                # the first whole picture's VSYNC, after KEY0's release (measured in the
                                           # Verilog runs: the configuration's last timing change sets it)
# ---- the UART to the chassis: 115200 baud from 25 MHz (217 clocks a bit), one byte at a time with a 2-clock gap
BIT_NS = 217 * 40
BYTE_NS = 10 * BIT_NS + 80
# ---- the order of things that happen at the same nanosecond (world_tb.sv writes its 10 ms rows before that
#      millisecond's world step: objects.csv's positions are the step before's)
P_RX, P_ROW, P_STEP, P_VSYNC, P_TICK, P_CALL, P_SEND = range(7)


# ==================================================================================================================
#  For controllers
# ==================================================================================================================
def channels63(picture):
    """The picture's three channels on the 0..63 scale the course's colour finders use: r = {R5, 0}, g = G6, b = {B5, 0}
    (int16 arrays, 480 x 640 each)."""
    p = np.asarray(picture)
    return ((p[..., 0] >> 3) << 1).astype(np.int16), (p[..., 1] >> 2).astype(np.int16), ((p[..., 2] >> 3) << 1).astype(np.int16)


def rgb565(picture):
    """The picture as the camera's 16-bit RGB565 words (480 x 640 uint16): what ov7670_capture's pixel output says."""
    p = np.asarray(picture).astype(np.uint16)
    return ((p[..., 0] >> 3) << 11) | ((p[..., 1] >> 2) << 5) | (p[..., 2] >> 3)


def load_controller(spec):
    """A controller: a step function, a module with step(), or a file name (my_controller.py, or file.py:function)."""
    if callable(spec):
        return spec
    if hasattr(spec, "step"):
        return spec.step
    path, _, fn = str(spec).partition(":")
    if not os.path.exists(path):
        sys.exit("loop.py: no controller file %s" % path)
    name = os.path.splitext(os.path.basename(path))[0]
    mod_spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(mod_spec)
    sys.path.insert(0, os.path.dirname(os.path.abspath(path)))
    mod_spec.loader.exec_module(mod)
    f = getattr(mod, fn or "step", None)
    if not callable(f):
        sys.exit("loop.py: %s has no function %s(picture, t_s, state)" % (path, fn or "step"))
    return f


# ==================================================================================================================
#  The world file: tools/world_file.py's reader, plus what the moving world and the expect lines need from it
# ==================================================================================================================
class _Reader(wf._Reader):
    """world_file's reader (robot_world.sv's rules and messages), keeping three things it reads but does not store:
    the places (bays and patches by name, for visit, avoid and near), the event lines' times and conditions, and the
    expect lines' numbers."""
    def __init__(self, w, seed):
        super().__init__(w, seed)
        self.places = []                 # dicts: name, disc, x, y, c, s, hl, hw (robot_world.sv's add_place)
        self.loop_goals = []             # robot_world.sv's push_expect(), one dict a goal
        self.expect_max_s = -1.0
        self.expect_to_end = False
        self._at = -1.0

    def make(self, kind, name, vals, got, rgb, band, bar, pts, slot, trig, echo, base):
        G = vals.get
        if kind == "bay":
            h = G("heading_deg", 0.0) * DEG
            self.places.append(dict(name=name, disc=False, x=G("x_m", 0.0), y=G("y_m", 0.0), c=math.cos(h), s=math.sin(h),
                                    hl=G("depth_mm", 400.0) / 2000.0, hw=G("width_mm", 350.0) / 2000.0))
        elif kind == "patch":
            h = G("heading_deg", 0.0) * DEG
            if "diameter_mm" in vals:
                r = vals["diameter_mm"] / 2000.0
                self.places.append(dict(name=name, disc=True, x=G("x_m", 0.0), y=G("y_m", 0.0), c=math.cos(h), s=math.sin(h), hl=r, hw=r))
            else:
                self.places.append(dict(name=name, disc=False, x=G("x_m", 0.0), y=G("y_m", 0.0), c=math.cos(h), s=math.sin(h),
                                        hl=G("length_mm", 200.0) / 2000.0, hw=G("width_mm", 200.0) / 2000.0))
        super().make(kind, name, vals, got, rgb, band, bar, pts, slot, trig, echo, base)

    def number(self, key, v, range_ok, dline, dword):
        out = super().number(key, v, range_ok, dline, dword)
        if key == "at_s":
            self._at = out[0]                # the event's time, drawn from its vary line if a seed says so
        return out

    def parse_event(self):
        self._at = -1.0
        super().parse_event()
        e = self.evts[-1]
        e.update(at=self._at, var="", op="", val=0.0, within=0.25, fire_t=-1.0, react=-1.0, done=False)
        for tok in self.toks[1:]:
            key, eq, v = tok.partition("=")
            if key == "when" and eq:
                op = ">" if ">" in v else "<"
                var, _, num = v.partition(op)
                if wf.is_number(num):
                    e.update(var=var, op=op, val=float(num))
            elif key == "within_m" and wf.is_number(v):
                e["within"] = float(v)

    def parse_expect(self):
        n_err = len(self.w.errors)
        super().parse_expect()
        kind = name = lst = via = avoid = ""
        v1, v2, v3, n, flag, wthn = -1.0, 0.0, -1.0, 1, False, 0.25
        num = lambda v: float(v) if wf.is_number(v) else 0.0
        for tok in self.toks[1:]:
            key, eq, v = tok.partition("=")
            if not eq:
                continue
            if key == "stop_within_m": kind, v1 = "stop", num(v)
            elif key == "of": name = v
            elif key == "min_m": v2 = num(v)
            elif key == "by_s": v3 = num(v)
            elif key == "never_touch": kind, name = "never_touch", v
            elif key == "visit": kind, lst = "visit", v
            elif key == "avoid": avoid = v
            elif key == "within_m": wthn = num(v)
            elif key == "in_order": flag = v == "1"
            elif key == "contact": kind, name = "contact", v
            elif key == "through": via = v
            elif key == "collected": kind, name = "collected", v
            elif key == "count": n = int(math.floor(num(v) + 0.5))
            elif key == "follow": kind, name = "follow", v
            elif key == "between_m":
                a, dots, b = v.partition("..")
                if dots and wf.is_number(a) and wf.is_number(b):
                    v1, v2 = float(a), float(b)
            elif key == "for_pct": v3 = num(v)
            elif key == "map_within_m": kind, v1 = "map", num(v)
            elif key == "max_s": self.expect_max_s = num(v)
            elif key == "run_to_end": self.expect_to_end = v == "1"
            elif key == "react_within_s": kind, v1 = "react", num(v)
            elif key == "after": name = v
        if len(self.w.errors) > n_err:
            return
        for k, nm, ls, a1, a2, a3, nn, fl in ((kind, name, via if kind == "contact" else lst, wthn if kind == "visit" else v1, v2, v3, n, flag),
                                              ("avoid" if avoid else "", "", avoid, wthn, 0.0, -1.0, 0, False)):
            if k:
                self.loop_goals.append(dict(kind=k, name=nm, list=ls, v1=a1, v2=a2, v3=a3, n=nn, flag=fl, line=self.line,
                                            t1=-1.0, t2=-1.0, m1=0.0, c1=0, c2=0, seen=set()))


def read_world(path, seed=0):
    """(World, reader): everything kept, the hidden things too (world_file.load() leaves out what an event shows)."""
    w = wf.World()
    r = _Reader(w, seed)
    r.read(path)
    return w, r


def glob(p, s):
    """robot_world.sv's glob(): * any run of characters, ? any one."""
    i = j = 0; star = -1; mark = 0
    while j < len(s):
        if i < len(p) and (p[i] == "?" or p[i] == s[j]): i += 1; j += 1
        elif i < len(p) and p[i] == "*": star = i; mark = j; i += 1
        elif star >= 0: i = star + 1; mark += 1; j = mark
        else: return False
    while i < len(p) and p[i] == "*": i += 1
    return i == len(p)


def mix32(v):
    return wf.mix32(v)


# ==================================================================================================================
#  The chassis: tb/ugv02_model.sv's behaviour (not its UART receiver or JSON parser: the loop sends it the numbers)
# ==================================================================================================================
class Chassis:
    V_PER_PWM, PWM_DEADBAND, TAU_S, TRACK_M, LATENCY_S = 0.005285, 15, 0.15, 0.617, 0.0   # the model's parameters
    PWM_MAX, TIMEOUT_S, DT_S = 255, 3.0, 0.001

    def __init__(self, log):
        self.log = log
        self.v_per_pwm, self.deadband, self.tau, self.track, self.latency = self.V_PER_PWM, self.PWM_DEADBAND, self.TAU_S, self.TRACK_M, self.LATENCY_S
        self.x = self.y = self.th = 0.0
        self.vl = self.vr = self.tl = self.tr = 0.0
        self.t_int = 0.0; self.t_last_cmd = -1.0; self.timed_out = False
        self.odometer = self.turned = 0.0
        self.commands = self.n_deadband = self.n_clamped = self.n_timeouts = 0
        self.last_l = self.last_r = 1.0e9

    def set_robot(self, v_step, deadband, track, tau, latency):
        if v_step >= 0.0: self.v_per_pwm = v_step
        if deadband >= 0: self.deadband = deadband
        if track > 0.0: self.track = track
        if tau >= 0.0: self.tau = tau
        if latency >= 0.0: self.latency = latency

    def set_pose(self, t, x, y, heading_deg):
        self.advance_to(t)
        self.x, self.y, self.th = x, y, heading_deg * PI / 180.0
        self.vl = self.vr = self.tl = self.tr = 0.0
        self.t_last_cmd = -1.0; self.timed_out = False

    def step(self, h):                       # one step of h seconds with the commands fixed (exact for the lag)
        a = math.exp(-h / self.tau) if self.tau > 0.0 else 0.0
        sl = self.tl * h + (self.vl - self.tl) * self.tau * (1.0 - a)
        sr = self.tr * h + (self.vr - self.tr) * self.tau * (1.0 - a)
        self.vl = self.tl + (self.vl - self.tl) * a
        self.vr = self.tr + (self.vr - self.tr) * a
        ds = (sl + sr) / 2.0
        dth = (sr - sl) / self.track
        chord = ds if abs(dth) < 1.0e-12 else 2.0 * (ds / dth) * math.sin(dth / 2.0)
        self.x += chord * math.cos(self.th + dth / 2.0)
        self.y += chord * math.sin(self.th + dth / 2.0)
        self.th += dth
        self.odometer += abs(ds); self.turned += abs(dth)

    def integrate(self, t):
        while t - self.t_int > 1.0e-12:
            h = min(self.DT_S, t - self.t_int)
            self.step(h)
            self.t_int += h

    def advance_to(self, t):                 # up to t, with the heartbeat stop on the way if it falls due
        if not self.timed_out and self.t_last_cmd >= 0.0 and (self.tl != 0.0 or self.tr != 0.0) and self.t_last_cmd + self.TIMEOUT_S <= t:
            t_stop = self.t_last_cmd + self.TIMEOUT_S
            self.integrate(t_stop)
            self.timed_out = True; self.tl = self.tr = 0.0; self.n_timeouts += 1
            self.log("[UGV02 @%0.6f s] no motion command for %0.1f s: the chassis's heartbeat stops the wheels (they slow down "
                     "through the %0.2f s lag). Send a command more often than every %0.1f s." % (t_stop, self.TIMEOUT_S, self.tau, self.TIMEOUT_S), True)
        self.integrate(t)

    def pwm_of(self, v):                     # a T:11 value: whole, within -255 .. 255 (the model rounds and clamps)
        w = -math.floor(-v + 0.5) if v < 0 else math.floor(v + 0.5)
        if w > self.PWM_MAX or w < -self.PWM_MAX:
            self.n_clamped += 1
            w = self.PWM_MAX if w > 0 else -self.PWM_MAX
        p = int(w)
        if p != 0 and -self.deadband <= p <= self.deadband:
            self.n_deadband += 1
        return p

    def speed_of_pwm(self, p):
        a = min(abs(p), self.PWM_MAX)
        if a <= self.deadband:
            return 0.0
        return (-1.0 if p < 0 else 1.0) * (a - self.deadband) * self.v_per_pwm

    def apply(self, t, l, r):
        self.advance_to(t)
        self.tl, self.tr = l, r
        self.timed_out = False

    def meaning(self, l, r):
        v, w = (l + r) / 2.0, (r - l) / self.track
        if l == 0.0 and r == 0.0: return "stop"
        if l == r: return "straight %s at %0.3f m/s" % ("ahead" if v > 0 else "back", abs(v))
        if l == -r: return "spin on the spot, %s at %0.2f rad/s (%0.0f deg/s)" % ("anticlockwise (left)" if w > 0 else "clockwise (right)", abs(w), abs(w) / DEG)
        return "%s at %0.3f m/s while turning %s at %0.2f rad/s (%0.0f deg/s, radius %0.2f m)" % (
            "forward" if v >= 0 else "backward", abs(v), "left" if w > 0 else "right", abs(w), abs(w) / DEG, abs(v / w))


# ==================================================================================================================
#  The world that moves: robot_world.sv's step() (balls, walkers, touches, the capture zone and the bin, gates, events)
#  and its expect lines. Positions live in the world_file objects' dicts (x, y, z), so the drawing sees them.
# ==================================================================================================================
class MovingWorld:
    G = 9.81

    def __init__(self, w, rd, log, seed):
        self.w, self.rd, self.log, self.seed = w, rd, log, seed
        self.O = w.objects
        rb = w.robot
        self.rob_len, self.rob_wid, self.rob_ht, self.rob_ctr = rb["length"], rb["width"], rb["height"], rb.get("centre", 0.0)
        self.cap_depth, self.cap_width = w.capture if w.capture else (0.0, 0.0)
        if w.bin:
            self.bin_len, self.bin_wid, self.bin_h = w.bin[0], w.bin[1], w.bin[2]
            self.bin_fwd = w.bin[3] if w.bin[3] is not None else -1.0e9
        else:
            self.bin_len = self.bin_wid = 0.0; self.bin_h = -1.0; self.bin_fwd = -1.0e9
        self.n_blocks = sum(1 for o in self.O if o["kind"] == "block")
        for o in self.O:
            o.update(vx=0.0, vy=0.0, vz=0.0, lvx=0.0, lvy=0.0, lvz=0.0, held=False, touch=False, capt=False, cf=0.0, cl=0.0,
                     cap_t=-1.0, hide=False, nb=0, wnext=0, wwait=0.0)
            if o["kind"] == "ball":
                o.setdefault("start", 0.0)
                if o["speed"] != 0.0 or o["up"] != 0.0 or o["start"] != 0.0:
                    hd = o["heading_deg"] * DEG
                    o.update(lvx=o["speed"] * math.cos(hd), lvy=o["speed"] * math.sin(hd), lvz=o["up"], held=True)
            elif o.get("walker"):
                o["held"] = True
        self.events = rd.evts
        for e in self.events:                # check_goals(): what an event releases waits for it; what it shows is hidden
            k = w.find(e["target"])
            if e["act"] == "release" and k >= 0:
                self.O[k]["held"] = True; self.O[k]["start"] = 1.0e30
            if e["act"] == "show":
                self.set_hidden(e["target"], True)
        self.patch_hide = [n in [e["target"] for e in self.events if e["act"] == "show"] for n in w.patch_names]
        self.goals = rd.loop_goals
        self.places = rd.places
        self.t_step = -1.0; self.t_first = 0.0
        self.rx_prev = self.ry_prev = self.rh_prev = 0.0
        self.rob_vx = self.rob_vy = self.rob_w = 0.0
        self.ev = []                         # every first touch: (t, k, speed, side)
        self.crossings = []                  # (t, k, gate index)
        self.n_capt = 0
        self.last_cmd = None
        self.reports = []                    # (t, x, y) m
        self.noise_n = 0
        self.ever_moved = False; self.still_since = -1.0; self.moved_m = 0.0; self.ex_started = False
        self.last_x = self.last_y = 0.0
        self.movers = [k for k, o in enumerate(self.O) if o["kind"] == "ball" or o.get("walker")]
        self.dynamic = bool(self.movers or w.gates or self.events or self.cap_depth > 0.0 or self.bin_len > 0.0)

    # ---- visible things, for the drawing and the ultrasonic sensors ------------------------------------------------
    def view(self):
        v = copy.copy(self.w)
        v.objects = [o for o in self.O if not o["hide"]]
        keep = [i for i, h in enumerate(self.patch_hide) if not h]
        v.patches = [self.w.patches[i] for i in keep]
        return v

    def set_hidden(self, name, h):
        for o in self.O:
            if o["name"] == name: o["hide"] = h
        if hasattr(self, "patch_hide"):
            for i, n in enumerate(self.w.patch_names):
                if n == name: self.patch_hide[i] = h

    def range_mm(self, k, x, y, heading, view):
        return wf.sonar_range_mm(view, k, x, y, heading / DEG)

    def reading_mm(self, k, x, y, heading, view):
        """robot_world.sv's reading_mm(): the range, then the sensor's noise and dropouts (the same rule; the draws are
        made once a reading here, not once a millisecond, so they are not the Verilog run's draws)."""
        r = self.range_mm(k, x, y, heading, view)
        s = self.w.sonars[k]
        noise, drop = s.get("noise_mm", 0.0), s.get("dropout", 0.0)
        if r < 0 or (noise == 0.0 and drop == 0.0):
            return r
        self.noise_n += 1
        u = mix32(mix32(self.seed ^ 0x51ED270B) ^ ((self.noise_n * 0x9E3779B9) & 0xFFFFFFFF) ^ (k + 1)) / 4294967296.0
        if u < drop:
            return -1
        u = mix32(mix32(self.seed ^ 0xA54FF53A) ^ ((self.noise_n * 0x85EBCA6B) & 0xFFFFFFFF) ^ (k + 1)) / 4294967296.0
        q = noise * (2.0 * u - 1.0)
        r = r + int(math.floor(abs(q) + 0.5)) * (1 if q >= 0 else -1)
        return max(20, r)

    # ---- where things are, for path.csv -------------------------------------------------------------------------
    def bearing_deg(self, k, x, y, h):
        o = self.O[k]; cf = self.w.camera["fwd"]
        px, py = x + cf * math.cos(h), y + cf * math.sin(h)
        a = math.atan2(o["y"] - py, o["x"] - px) - h
        while a > PI: a -= 2.0 * PI
        while a <= -PI: a += 2.0 * PI
        return a / DEG

    def range_m(self, k, x, y, h):
        o = self.O[k]; cf = self.w.camera["fwd"]
        return math.hypot(o["x"] - (x + cf * math.cos(h)), o["y"] - (y + cf * math.sin(h)))

    def sonar_gap_m(self, k, x, y, h):
        o = self.O[k]; sf = self.w.sonars[0]["fwd"]
        sx, sy = x + sf * math.cos(h), y + sf * math.sin(h)
        if o["kind"] == "block":
            pu = (sx - o["x"]) * o["c"] + (sy - o["y"]) * o["s"]; pv = -(sx - o["x"]) * o["s"] + (sy - o["y"]) * o["c"]
            cu = max(-o["hl"], min(o["hl"], pu)); cv = max(-o["hw"], min(o["hw"], pv))
            return math.hypot(pu - cu, pv - cv)
        return math.hypot(o["x"] - sx, o["y"] - sy) - o["r"]

    # ---- things that move ---------------------------------------------------------------------------------------
    def move_ball(self, o, h, t_end, now):
        if o["held"]:
            if t_end < o["start"]:
                return
            o["held"] = False; o["vx"], o["vy"], o["vz"] = o["lvx"], o["lvy"], o["lvz"]
            h = min(h, t_end - o["start"])
            self.log('[WORLD @%0.3f s] "%s" is %s: %0.2f m/s towards %0.1f deg%s' % (
                now, o["name"], "thrown" if o["lvz"] > 0.0 or o["z"] > o["r"] + 1.0e-6 else "rolled", math.hypot(o["vx"], o["vy"]),
                math.atan2(o["vy"], o["vx"]) / DEG, ", %0.2f m/s up" % o["lvz"] if o["lvz"] != 0.0 else ""))
        if o["z"] > o["r"] + 1.0e-9 or o["vz"] > 0.0:            # in the air: gravity, then the bounce
            o["vz"] -= self.G * h
            o["x"] += o["vx"] * h; o["y"] += o["vy"] * h; o["z"] += o["vz"] * h
            if o["z"] <= o["r"]:
                o["z"] = o["r"]
                if o["vz"] < 0.0:
                    o["nb"] += 1
                    if o["nb"] <= 3:
                        self.log('[WORLD @%0.3f s] "%s" bounces at (%0.2f, %0.2f) m, landing at %0.2f m/s%s' % (
                            now, o["name"], o["x"], o["y"], -o["vz"], " (further bounces are not reported)" if o["nb"] == 3 else ""))
                    o["vz"] = -o["bounce"] * o["vz"]
                    if o["vz"] < 0.15:
                        o["vz"] = 0.0
        else:                                                      # rolling: slowing at a constant rate
            sp = math.hypot(o["vx"], o["vy"])
            if sp > 0.0:
                ns = max(0.0, sp - o["decel"] * h)
                o["x"] += o["vx"] * (sp + ns) / (2.0 * sp) * h; o["y"] += o["vy"] * (sp + ns) / (2.0 * sp) * h
                o["vx"] *= ns / sp; o["vy"] *= ns / sp
                if ns == 0.0:
                    self.log('[WORLD @%0.3f s] "%s" has rolled to a stop at (%0.2f, %0.2f) m' % (now, o["name"], o["x"], o["y"]))

    def move_walker(self, o, h, t_end, now):
        o["vx"] = o["vy"] = 0.0
        if o["held"]:
            if t_end < o["start"]:
                return
            o["held"] = False
            self.log('[WORLD @%0.3f s] "%s" sets off at %0.2f m/s' % (now, o["name"], o["speed"]))
            h = min(h, t_end - o["start"])
            if h <= 0.0:
                return
        if o["wwait"] > 0.0:
            o["wwait"] -= h
            return
        path = o["path"]
        if o["wnext"] >= len(path):
            if not o["loop"] or not path:
                return
            o["wnext"] = 0
        tx, ty = path[o["wnext"]]
        d = math.hypot(tx - o["x"], ty - o["y"])
        s = o["speed"] * h
        if d <= s:
            o["vx"] = (tx - o["x"]) / h; o["vy"] = (ty - o["y"]) / h
            o["x"], o["y"] = tx, ty; o["wnext"] += 1; o["wwait"] = o["pause"]
            self.log('[WORLD @%0.3f s] "%s" reaches waypoint %d (%0.2f, %0.2f) m%s' % (
                now, o["name"], o["wnext"], tx, ty, " and stops there" if o["wnext"] >= len(path) and not o["loop"] else ""))
        else:
            o["vx"] = (tx - o["x"]) / d * o["speed"]; o["vy"] = (ty - o["y"]) / d * o["speed"]
            o["x"] += o["vx"] * h; o["y"] += o["vy"] * h

    def ball_vs_cylinders(self, b, now):
        for c in self.O:
            if c["kind"] != "cyl" or c["hide"] or b["z"] - b["r"] > c["top"]:
                continue
            dx, dy = b["x"] - c["x"], b["y"] - c["y"]; d = math.hypot(dx, dy)
            if d >= b["r"] + c["r"] or d < 1.0e-9:
                continue
            nx, ny = dx / d, dy / d
            vn = (b["vx"] - c["vx"]) * nx + (b["vy"] - c["vy"]) * ny
            if vn < 0.0:
                b["vx"] -= (1.0 + b["bounce"]) * vn * nx; b["vy"] -= (1.0 + b["bounce"]) * vn * ny
                self.log('[WORLD @%0.3f s] "%s" bounces off "%s" at %0.2f m/s' % (now, b["name"], c["name"], -vn))
            b["x"] = c["x"] + nx * (b["r"] + c["r"] + 1.0e-4); b["y"] = c["y"] + ny * (b["r"] + c["r"] + 1.0e-4)

    def ball_vs_blocks(self, b, now):
        for c in self.O:
            if c["kind"] != "block" or c["hide"] or b["z"] - b["r"] > c["top"] or b["z"] + b["r"] < c["z0"]:
                continue
            qx, qy = b["x"] - c["x"], b["y"] - c["y"]
            pu = qx * c["c"] + qy * c["s"]; pv = -qx * c["s"] + qy * c["c"]
            cu = max(-c["hl"], min(c["hl"], pu)); cv = max(-c["hw"], min(c["hw"], pv))
            du, dv = pu - cu, pv - cv; d = math.hypot(du, dv)
            if d >= b["r"]:
                continue
            if d > 1.0e-9: nu, nv = du / d, dv / d
            elif c["hl"] - abs(pu) < c["hw"] - abs(pv): nu, nv = (1.0 if pu >= 0.0 else -1.0), 0.0; cu = nu * c["hl"]
            else: nu, nv = 0.0, (1.0 if pv >= 0.0 else -1.0); cv = nv * c["hw"]
            nx = nu * c["c"] - nv * c["s"]; ny = nu * c["s"] + nv * c["c"]
            vn = b["vx"] * nx + b["vy"] * ny
            if vn < 0.0:
                b["vx"] -= (1.0 + b["bounce"]) * vn * nx; b["vy"] -= (1.0 + b["bounce"]) * vn * ny
                self.log('[WORLD @%0.3f s] "%s" bounces off the %s "%s" at %0.2f m/s' % (now, b["name"], c["sub"], c["name"], -vn))
            r = b["r"] + 1.0e-4
            b["x"] = c["x"] + (cu + nu * r) * c["c"] - (cv + nv * r) * c["s"]
            b["y"] = c["y"] + (cu + nu * r) * c["s"] + (cv + nv * r) * c["c"]

    def robot_vs_block(self, o, x, y, h):
        """(touching, side, speed): the robot's outline against a block, by their separating axes."""
        if o["z0"] >= self.rob_ht:
            return False, "", 0.0
        c, s = math.cos(h), math.sin(h)
        hl, hw = self.rob_len / 2.0, self.rob_wid / 2.0
        rx, ry = x + self.rob_ctr * c, y + self.rob_ctr * s
        for nx, ny in ((c, s), (-s, c), (o["c"], o["s"]), (-o["s"], o["c"])):
            ra = hl * abs(c * nx + s * ny) + hw * abs(-s * nx + c * ny)
            rb = o["hl"] * abs(o["c"] * nx + o["s"] * ny) + o["hw"] * abs(-o["s"] * nx + o["c"] * ny)
            if abs((o["x"] - rx) * nx + (o["y"] - ry) * ny) > ra + rb:
                return False, "", 0.0
        pu = (rx - o["x"]) * o["c"] + (ry - o["y"]) * o["s"]; pv = -(rx - o["x"]) * o["s"] + (ry - o["y"]) * o["c"]
        cu = max(-o["hl"], min(o["hl"], pu)); cv = max(-o["hw"], min(o["hw"], pv))
        wx = o["x"] + cu * o["c"] - cv * o["s"]; wy = o["y"] + cu * o["s"] + cv * o["c"]
        lf = (wx - rx) * c + (wy - ry) * s; ll = -(wx - rx) * s + (wy - ry) * c
        side = ("front" if lf > 0.0 else "back") if abs(lf) / hl >= abs(ll) / hw else ("left side" if ll > 0.0 else "right side")
        n = math.hypot(wx - rx, wy - ry)
        vpx = self.rob_vx - self.rob_w * (wy - y); vpy = self.rob_vy + self.rob_w * (wx - x)
        sp = max(0.0, (vpx * (wx - rx) + vpy * (wy - ry)) / n) if n > 1.0e-9 else 0.0
        return True, side, sp

    def robot_contacts(self, x, y, h, now):
        c, s = math.cos(h), math.sin(h)
        hl, hw = self.rob_len / 2.0, self.rob_wid / 2.0
        reach = math.hypot(hl, hw) + abs(self.rob_ctr)
        for k, o in enumerate(self.O):
            if o["capt"] or o["hide"]:
                o["touch"] = False; continue
            if math.hypot(o["x"] - x, o["y"] - y) > reach + o["r"] + 1.0e-6:   # (a quick test: too far apart to touch)
                o["touch"] = False; continue
            if o["kind"] == "block":
                hit, side, sp = self.robot_vs_block(o, x, y, h)
                if not hit:
                    o["touch"] = False; continue
                if not o["touch"]:
                    self.ev.append((now, k, sp, side))
                    self.log('[WORLD @%0.3f s] CRASH: the robot\'s %s runs into the %s "%s" at %0.2f m/s (the chassis model does not stop it: '
                             'it drives on through)' % (now, side, o["sub"], o["name"], sp), True)
                o["touch"] = True
                continue
            if o["kind"] == "ball" and o["z"] - o["r"] >= self.rob_ht:
                o["touch"] = False; continue
            if o["kind"] == "ball" and self.bin_len > 0.0 and o["z"] > self.bin_rim() and self.over_bin(o, x, y, h):
                o["touch"] = False; continue
            qx, qy = o["x"] - x, o["y"] - y
            lf = qx * c + qy * s - self.rob_ctr; ll = -qx * s + qy * c
            cf = max(-hl, min(hl, lf)); cl = max(-hw, min(hw, ll))
            df, dl = lf - cf, ll - cl; d = math.hypot(df, dl)
            if d >= o["r"]:
                o["touch"] = False; continue
            if d > 1.0e-9: nf, nl = df / d, dl / d
            elif hl - abs(lf) < hw - abs(ll): nf, nl = (1.0 if lf >= 0.0 else -1.0), 0.0; cf = nf * hl
            else: nf, nl = 0.0, (1.0 if ll >= 0.0 else -1.0); cl = nl * hw
            side = ("front" if nf > 0.0 else "back") if abs(nf) >= abs(nl) else ("left side" if nl > 0.0 else "right side")
            nwx, nwy = nf * c - nl * s, nf * s + nl * c
            cpx, cpy = (cf + self.rob_ctr) * c - cl * s, (cf + self.rob_ctr) * s + cl * c
            vpx, vpy = self.rob_vx - self.rob_w * cpy, self.rob_vy + self.rob_w * cpx
            rvn = (o["vx"] - vpx) * nwx + (o["vy"] - vpy) * nwy
            sp = -rvn
            if o["kind"] == "ball":                                 # it bounces off the robot, which is far heavier
                if rvn < 0.0:
                    o["vx"] -= (1.0 + o["bounce"]) * rvn * nwx; o["vy"] -= (1.0 + o["bounce"]) * rvn * nwy
                o["x"] = x + cpx + nwx * (o["r"] + 1.0e-4); o["y"] = y + cpy + nwy * (o["r"] + 1.0e-4)
            if not o["touch"]:
                self.ev.append((now, k, max(0.0, sp), side))
                if o["kind"] == "ball":
                    self.log('[WORLD @%0.3f s] CONTACT: the robot\'s %s hits "%s" at %0.2f m/s; the ball now goes %0.2f m/s towards %0.0f deg' % (
                        now, side, o["name"], max(0.0, sp), math.hypot(o["vx"], o["vy"]), math.atan2(o["vy"], o["vx"]) / DEG), True)
                else:
                    self.log('[WORLD @%0.3f s] CRASH: the robot\'s %s runs into %s"%s" at %0.2f m/s (the chassis model does not stop it: it '
                             'drives on through)' % (now, side, "the walker " if o.get("walker") else "", o["name"], max(0.0, sp)), True)
            o["touch"] = True

    def bin_rim(self):
        return self.bin_h if self.bin_h > 0.0 else self.rob_ht

    def bin_ctr(self):
        return self.bin_fwd if self.bin_fwd > -1.0e8 else self.rob_ctr

    def over_bin(self, o, x, y, h):
        lf = (o["x"] - x) * math.cos(h) + (o["y"] - y) * math.sin(h) - self.bin_ctr()
        ll = -(o["x"] - x) * math.sin(h) + (o["y"] - y) * math.cos(h)
        return abs(lf) <= self.bin_len / 2.0 and abs(ll) <= self.bin_wid / 2.0

    def into_bin(self, o, z_before, x, y, h, now):
        if not (z_before > self.bin_rim() and o["z"] <= self.bin_rim() and o["vz"] < 0.0 and self.over_bin(o, x, y, h)):
            return
        c, s = math.cos(h), math.sin(h)
        o.update(capt=True, cf=(o["x"] - x) * c + (o["y"] - y) * s, cl=-(o["x"] - x) * s + (o["y"] - y) * c, cap_t=now, hide=True,
                 held=False, vz=0.0, z=self.bin_rim())
        self.n_capt += 1
        self.log('[WORLD @%0.3f s] CAPTURED: ball "%s" at %0.3f s, into the bin (%d caught so far)' % (now, o["name"], now, self.n_capt), True)

    def capture_and_carry(self, x, y, h, now):
        c, s = math.cos(h), math.sin(h)
        f0 = self.rob_ctr + self.rob_len / 2.0
        for o in self.O:
            if o["kind"] != "ball":
                continue
            if o["capt"]:
                o["x"] = x + o["cf"] * c - o["cl"] * s; o["y"] = y + o["cf"] * s + o["cl"] * c
                o["vx"], o["vy"], o["vz"] = self.rob_vx, self.rob_vy, 0.0
                continue
            if o["z"] - o["r"] >= self.rob_ht:
                continue
            lf = (o["x"] - x) * c + (o["y"] - y) * s; ll = -(o["x"] - x) * s + (o["y"] - y) * c
            if self.cap_depth > 0.0 and f0 <= lf <= f0 + self.cap_depth and abs(ll) <= self.cap_width / 2.0:
                o.update(capt=True, cf=lf, cl=ll, cap_t=now, held=False, vz=0.0, z=o["r"])
                self.n_capt += 1
                self.log('[WORLD @%0.3f s] CAPTURED: ball "%s" at %0.3f s (%d caught so far)' % (now, o["name"], now, self.n_capt), True)

    def gate_cross(self, k, ax, ay, bx, by, now):
        for g, (gn, gx0, gy0, gx1, gy1) in enumerate(self.w.gates):
            d1 = (gx1 - gx0) * (ay - gy0) - (gy1 - gy0) * (ax - gx0)
            d2 = (gx1 - gx0) * (by - gy0) - (gy1 - gy0) * (bx - gx0)
            d3 = (bx - ax) * (gy0 - ay) - (by - ay) * (gx0 - ax)
            d4 = (bx - ax) * (gy1 - ay) - (by - ay) * (gx1 - ax)
            if ((d1 < 0.0 <= d2) or (d2 < 0.0 <= d1)) and ((d3 < 0.0 <= d4) or (d4 < 0.0 <= d3)):
                self.crossings.append((now, k, g))
                self.log('[WORLD @%0.3f s] %s goes through the gate "%s"' % (now, "the robot" if k < 0 else '"%s"' % self.O[k]["name"], gn), True)

    def run_events(self, x, y, h, now):
        for e in self.events:
            if e["done"]:
                continue
            if e["at"] >= 0.0: go = now - self.t_first >= e["at"]
            elif e["near"]: go = self.robot_at(e["near"], e["within"], x, y, h)
            else:
                v = x if e["var"] == "robot_x_m" else y if e["var"] == "robot_y_m" else h / DEG
                go = v > e["val"] if e["op"] == ">" else v < e["val"]
            if not go:
                continue
            e["done"] = True
            e["fire_t"] = self.t_first + e["at"] if e["at"] >= 0.0 else now
            k = self.w.find(e["target"])
            if e["act"] == "release" and k >= 0:
                self.O[k]["start"] = now; self.O[k]["held"] = True
            if e["act"] in ("show", "hide"):
                self.set_hidden(e["target"], e["act"] == "hide")
            self.log('[WORLD @%0.3f s] EVENT "%s" (world file line %d): %s "%s"' % (now, e["name"], e["line"], e["act"], e["target"]), True)

    def step(self, now, x, y, h):
        """robot_world.sv's step(): the moving things on to now, in steps of at most 1 ms; then the touches, the capture
        zone, the gates and the events."""
        if self.t_step < 0.0:
            self.t_step = now; self.t_first = now; self.rx_prev, self.ry_prev, self.rh_prev = x, y, h
            return
        dt = now - self.t_step
        if dt <= 0.0:
            return
        self.rob_vx, self.rob_vy, self.rob_w = (x - self.rx_prev) / dt, (y - self.ry_prev) / dt, (h - self.rh_prev) / dt
        if self.dynamic:
            n = max(1, int(math.ceil(dt / 0.001 - 1.0e-9)))
            hh = dt / n
            prev = [(o["x"], o["y"]) for o in self.O] if self.w.gates else None
            for i in range(1, n + 1):
                for k in self.movers:
                    o = self.O[k]
                    if o["kind"] == "ball":
                        if not o["capt"]:
                            zb = o["z"]
                            self.move_ball(o, hh, self.t_step + hh * i, now)
                            if self.bin_len > 0.0: self.into_bin(o, zb, x, y, h, now)
                            if not o["capt"]:
                                self.ball_vs_cylinders(o, now)
                                if self.n_blocks > 0: self.ball_vs_blocks(o, now)
                    else:
                        self.move_walker(o, hh, self.t_step + hh * i, now)
            if self.cap_depth > 0.0 or self.bin_len > 0.0:
                self.capture_and_carry(x, y, h, now)
        self.robot_contacts(x, y, h, now)
        if self.w.gates:
            for k, o in enumerate(self.O):
                if o["kind"] != "block" and (prev[k][0] != o["x"] or prev[k][1] != o["y"]):
                    self.gate_cross(k, prev[k][0], prev[k][1], o["x"], o["y"], now)
            self.gate_cross(-1, self.rx_prev, self.ry_prev, x, y, now)
        if self.events:
            self.run_events(x, y, h, now)
        self.t_step = now; self.rx_prev, self.ry_prev, self.rh_prev = x, y, h

    # ---- the design's commands, for the reaction times ------------------------------------------------------------
    def command_line(self, tlr, t0, line, now):
        if tlr == self.last_cmd:
            return
        self.last_cmd = tlr
        for e in self.events:
            if e["done"] and e["react"] < 0.0 and t0 >= e["fire_t"]:
                e["react"] = t0 - e["fire_t"]
                self.log('[WORLD @%0.3f s] REACTION: the design changed its command %0.3f s after the event "%s" (the event at %0.3f s, the '
                         "line's first byte at %0.3f s: %s)" % (now, e["react"], e["name"], e["fire_t"], t0, line), True)

    # ---- the expect lines: robot_world.sv's expect_tick(), expect_done() and expect_end() ------------------------------
    @staticmethod
    def point_rect(px, py, cx, cy, c, s, hl, hw):
        u = (px - cx) * c + (py - cy) * s; v = -(px - cx) * s + (py - cy) * c
        du, dv = max(0.0, abs(u) - hl), max(0.0, abs(v) - hw)
        return math.hypot(du, dv)

    def robot_gap(self, k, x, y, h):
        o = self.O[k]
        c, s = math.cos(h), math.sin(h)
        hl, hw = self.rob_len / 2.0, self.rob_wid / 2.0
        rx, ry = x + self.rob_ctr * c, y + self.rob_ctr * s
        if o["kind"] != "block":
            return max(0.0, self.point_rect(o["x"], o["y"], rx, ry, c, s, hl, hw) - o["r"])
        if self.robot_vs_block(o, x, y, h)[0]:
            return 0.0
        best = 1.0e9
        for a in (-1, 1):
            for b in (-1, 1):
                cx, cy = rx + a * hl * c - b * hw * s, ry + a * hl * s + b * hw * c
                best = min(best, self.point_rect(cx, cy, o["x"], o["y"], o["c"], o["s"], o["hl"], o["hw"]))
                ax, ay = o["x"] + a * o["hl"] * o["c"] - b * o["hw"] * o["s"], o["y"] + a * o["hl"] * o["s"] + b * o["hw"] * o["c"]
                best = min(best, self.point_rect(ax, ay, rx, ry, c, s, hl, hw))
        return best

    def robot_at(self, name, within, x, y, h):
        for p in self.places:
            if p["name"] == name:
                if p["disc"]:
                    return (x - p["x"]) ** 2 + (y - p["y"]) ** 2 <= p["hl"] * p["hl"]
                return self.point_rect(x, y, p["x"], p["y"], p["c"], p["s"], p["hl"], p["hw"]) == 0.0
        k = self.w.find(name)
        return k >= 0 and self.robot_gap(k, x, y, h) <= within

    def contacts_with(self, k):
        return sum(1 for e in self.ev if k < 0 or e[1] == k)

    def first_contact_s(self, k):
        for e in self.ev:
            if k < 0 or e[1] == k:
                return e[0]
        return -1.0

    def crossed(self, k, gate):
        return any(c[1] == k and self.w.gates[c[2]][0] == gate for c in self.crossings)

    def n_matching_captured(self, pat):
        return sum(1 for o in self.O if o["capt"] and glob(pat, o["name"]))

    def event_index(self, name):
        for i, e in enumerate(self.events):
            if e["name"] == name:
                return i
        return -1

    def expect_tick(self, now, x, y, h, vl, vr):
        if not self.ex_started:
            self.ex_started = True; self.last_x, self.last_y = x, y
        self.moved_m += math.hypot(x - self.last_x, y - self.last_y); self.last_x, self.last_y = x, y
        if abs(vl) < 0.005 and abs(vr) < 0.005:
            if self.still_since < 0.0: self.still_since = now
        else:
            self.still_since = -1.0; self.ever_moved = True
        for g in self.goals:
            if g["kind"] in ("visit", "avoid"):
                names = [n for n in g["list"].split(",") if n]
                for j, nm in enumerate(names):
                    if j in g["seen"] or not self.robot_at(nm, g["v1"], x, y, h):
                        continue
                    g["seen"].add(j)
                    if g["kind"] == "visit":
                        if g["flag"] and j != g["c2"]: g["m1"] = 1.0
                        g["c2"] += 1
                        self.log('[WORLD @%0.3f s] the robot is at "%s" (expect visit, %d of %d)' % (now, nm, g["c2"], len(names)), True)
                    else:
                        if g["t1"] < 0.0: g["t1"] = now; g["name"] = nm
                        self.log('[WORLD @%0.3f s] the robot is at "%s", which it must avoid' % (now, nm), True)
            if g["kind"] == "follow":
                k = self.w.find(g["name"])
                if k >= 0 and not self.O[k]["held"]:
                    gp = self.robot_gap(k, x, y, h)
                    g["c1"] += 1
                    if g["v1"] <= gp <= g["v2"]: g["c2"] += 1
                    g["t1"] = gp if g["c1"] == 1 else min(g["t1"], gp); g["t2"] = gp if g["c1"] == 1 else max(g["t2"], gp)

    def expect_done(self, now, x, y, h):
        anyg = False
        for g in self.goals:
            k = g["kind"]
            if k == "stop":
                anyg = True
                if not (self.still_since >= 0.0 and now - self.still_since >= 0.5 and self.moved_m > 0.01 and
                        self.robot_gap(self.w.find(g["name"]), x, y, h) <= g["v1"]): return False
            elif k == "contact":
                anyg = True
                kk = self.w.find(g["name"])
                if self.contacts_with(kk) == 0 or (g["list"] and not self.crossed(kk, g["list"])): return False
            elif k == "collected":
                anyg = True
                if self.n_matching_captured(g["name"]) < g["n"]: return False
            elif k == "react":
                anyg = True
                i = self.event_index(g["name"])
                if i < 0 or self.events[i]["react"] < 0.0: return False
            elif k == "visit":
                anyg = True
                if g["c2"] < len([n for n in g["list"].split(",") if n]): return False
            elif k in ("follow", "map"):
                return False
        return anyg and self.ever_moved and self.still_since >= 0.0 and now - self.still_since >= 0.5

    def expect_end(self, now, x, y, h):
        out = []
        for g in self.goals:
            k = g["kind"]; s = ""; ok = True
            if k == "stop":
                kk = self.w.find(g["name"]); gp = self.robot_gap(kk, x, y, h)
                ok = (self.still_since >= 0.0 and now - self.still_since >= 0.5 and self.moved_m > 0.01 and gp <= g["v1"] and gp >= g["v2"]
                      and (g["v3"] < 0.0 or self.still_since <= g["v3"]))
                s = ('the robot was still moving at the end, %0.3f m from "%s"' % (gp, g["name"]) if self.still_since < 0.0 or now - self.still_since < 0.5
                     else "the robot never moved" if self.moved_m <= 0.01
                     else 'the robot stopped %0.3f m from "%s" at %0.2f s' % (gp, g["name"], self.still_since))
                s += " (expect stop_within_m=%0.3f%s%s)" % (g["v1"], ", at least %0.3f m" % g["v2"] if g["v2"] > 0.0 else "",
                                                           ", by %0.1f s" % g["v3"] if g["v3"] >= 0.0 else "")
            elif k == "never_touch":
                hits = [e for e in self.ev if glob(g["name"], self.O[e[1]]["name"])]
                ok = not hits
                s = ("the robot touched nothing called %s (expect never_touch)" % g["name"] if ok else
                     'the robot touched %d thing(s) called %s, first "%s" at %0.2f s (expect never_touch)' % (len(hits), g["name"], self.O[hits[0][1]]["name"], hits[0][0]))
            elif k == "visit":
                names = [n for n in g["list"].split(",") if n]
                ok = g["c2"] == len(names) and g["m1"] == 0.0
                s = "the robot went to %d of %d places (%s)%s (expect visit)" % (g["c2"], len(names), g["list"], ", but not in the order given" if g["m1"] != 0.0 else "")
            elif k == "avoid":
                ok = g["t1"] < 0.0
                s = ("the robot kept away from %s (expect avoid)" % g["list"] if ok else
                     'the robot went to "%s", which it must avoid, at %0.2f s (expect avoid)' % (g["name"], g["t1"]))
            elif k == "contact":
                kk = self.w.find(g["name"]); n = self.contacts_with(kk)
                ok = n > 0 and (not g["list"] or self.crossed(kk, g["list"]))
                s = 'the robot %s "%s"%s%s (expect contact)' % ("touched" if n > 0 else "never touched", g["name"], " at %0.2f s" % self.first_contact_s(kk) if n > 0 else "",
                                                               "" if not g["list"] else ', and it went through the gate "%s"' % g["list"] if self.crossed(kk, g["list"])
                                                               else ', but it did not go through the gate "%s"' % g["list"])
            elif k == "react":
                i = self.event_index(g["name"]); e = self.events[i] if i >= 0 else None
                ok = e is not None and e["done"] and 0.0 <= e["react"] <= g["v1"]
                if e is None or not e["done"]: s = 'the event "%s" never happened (expect react_within_s)' % g["name"]
                elif e["react"] < 0.0: s = 'the design never changed its command after the event "%s" at %0.3f s (expect react_within_s=%0.3f)' % (g["name"], e["fire_t"], g["v1"])
                else: s = 'the design changed its command %0.3f s after the event "%s" (expect react_within_s=%0.3f)' % (e["react"], g["name"], g["v1"])
            elif k == "collected":
                n = self.n_matching_captured(g["name"]); ok = n >= g["n"]
                s = "%d ball(s) called %s collected, of %d wanted (expect collected)" % (n, g["name"], g["n"])
            elif k == "follow":
                ok = g["c1"] > 0 and 100.0 * g["c2"] / g["c1"] >= g["v3"]
                s = ('"%s" never moved (expect follow)' % g["name"] if g["c1"] == 0 else
                     'the robot was %0.2f to %0.2f m from "%s", in %0.2f..%0.2f m for %0.0f %% of the time (expect at least %0.0f %%)' % (
                         g["t1"], g["t2"], g["name"], g["v1"], g["v2"], 100.0 * g["c2"] / g["c1"], g["v3"]))
            elif k == "map":
                pts = [(o["x"], o["y"]) for o in self.O if glob(g["name"], o["name"])] + [(p["x"], p["y"]) for p in self.places if glob(g["name"], p["name"])]
                found = sum(1 for (px, py) in pts if min([math.hypot(rx - px, ry - py) for _, rx, ry in self.reports] or [1.0e9]) <= g["v1"])
                stray = sum(1 for _, rx, ry in self.reports if min([math.hypot(rx - px, ry - py) for px, py in pts] or [1.0e9]) > g["v1"])
                ok = len(pts) > 0 and found == len(pts) and stray == 0
                s = "the design reported %d of %d %s within %0.2f m, and %d report(s) near none of them (expect map_within_m)" % (found, len(pts), g["name"], g["v1"], stray)
            if s:
                out.append((ok, s))
        return out


# ==================================================================================================================
#  The loop
# ==================================================================================================================
class Result:
    """What a run did: rows (path.csv's, as dicts of numbers), objects (objects.csv's rows), contacts (the first touches:
    t, name, speed, side), checks ((ok, text) for each expect line), passed, t_end, wall_s, log (sim.log's lines)."""


class Loop:
    def __init__(self, world, controller, seed=0, max_s=None, out=None, latency_frames=1, send="periodic", period_ms=50,
                 key0_ms=20.0, pose=None, target=None, frames_every=4, verbose=False, quiet=False):
        self.world_path, self.seed = world, seed
        self.step_fn = load_controller(controller)
        self.max_s_arg, self.out, self.N = max_s, out, int(latency_frames)
        self.send_mode, self.period_ns = send, int(round(period_ms * 1e6))
        self.key0_ns = int(round(key0_ms * 1e6))
        self.pose_arg, self.target_name, self.frames_every = pose, target, frames_every
        self.verbose, self.quiet = verbose, quiet
        if self.N < 0:
            sys.exit("loop.py: --latency_frames is 0 or more")
        if send not in ("periodic", "on_change"):
            sys.exit("loop.py: --send is periodic (as chassis_drive.sv) or on_change (a new command as soon as the PWMs change)")
        self.lines = []

    # ---- the log: sim.log gets everything; the terminal what matters --------------------------------------------------
    def log(self, s, show=False):
        self.lines.append(s)
        if (show or self.verbose) and not self.quiet:
            print(s)

    def run(self):
        wall0 = time.time()
        w, rd = read_world(self.world_path, self.seed)
        if w.errors:
            for f, ln, msg in w.errors:
                print("%s:%d: %s" % (f, ln, msg))
            sys.exit("loop.py: the world file %s has mistakes (above)" % self.world_path)
        self.w, self.rd = w, rd
        world = self.world = MovingWorld(w, rd, self.log, self.seed)
        ch = self.chassis = Chassis(self.log)
        self.R = wf.rays(w)
        # the picture a design receives, from the sensor's: which scene pixel each of the 640 x 480 comes from, and
        # RGB565's colours (wf.design_view(), as look-up tables)
        col, row = np.arange(640), np.arange(480)
        ax = np.clip(8 + 639 - col, 0, wf.ARRAY_W - 1); ay = np.clip(480 - row, 0, wf.ARRAY_H - 1)
        self.sx = (ax * wf.SCENE_W // wf.ARRAY_W)[None, :]; self.sy = (ay * wf.SCENE_H // wf.ARRAY_H)[:, None]
        v = np.arange(256)
        self.lut = np.stack([((v >> 3) << 3) | (v >> 5), ((v >> 2) << 2) | (v >> 6), ((v >> 3) << 3) | (v >> 5)], -1).astype(np.uint8)
        self.ch3 = np.arange(3)

        max_s = self.max_s_arg if self.max_s_arg is not None else rd.expect_max_s if rd.expect_max_s > 0.0 else 3.0
        x0, y0, h0 = (w.robot["x"], w.robot["y"], w.robot["heading_deg"]) if w.robot["given"] else (0.0, 0.0, 0.0)
        if self.pose_arg:
            x0, y0, h0 = self.pose_arg
        c = w.chassis
        ch.set_robot(c.get("v_per_pwm_mmps", -1000.0) / 1000.0, int(math.floor(c["deadband"] + 0.5)) if "deadband" in c else -1,
                     c.get("track_m", -1.0), c.get("tau_s", -1.0), c.get("latency_s", -1.0))
        ch.set_pose(0.0, x0, y0, h0)
        world.step(0.0, x0, y0, h0 * DEG)
        target = -1
        if self.target_name:
            target = w.find(self.target_name)
            if target < 0:
                self.log("[loop] --target %s: nothing in the world is called that (path.csv's target columns stay 0)" % self.target_name, True)
        else:
            for g in rd.loop_goals:
                if g["kind"] in ("stop", "contact", "follow") and w.find(g["name"]) >= 0:
                    target = w.find(g["name"]); break
        self.describe(max_s, x0, y0, h0)
        if target >= 0:
            self.log("[plot] target %s" % w.objects[target]["name"])
        self.log("SAMPLED: seed %d:%s" % (self.seed, " (none: without a seed the world is as its plain values say)" if self.seed == 0 else
                                                     " " + " ".join(w.sampled) if w.sampled else " (the world file has no vary lines)"))

        sonar_cols = len(w.sonars) > 1 or w.sonar_moved
        if self.out:
            os.makedirs(os.path.join(self.out, "frames"), exist_ok=True)
            for f in os.listdir(os.path.join(self.out, "frames")):
                if f.startswith("cam_") and (f.endswith(".ppm") or f.endswith(".png")):
                    os.remove(os.path.join(self.out, "frames", f))
        rows, objrows, frames_saved = [], [], []
        state = {}
        self.pwm = (0, 0)                     # the design's registers: what it would send now
        self.sent = None                      # the last line's (L, R), for on_change's "changed"
        self.uart_free_ns = 0
        self.pending = False
        self.n_lines = 0
        pictures = {}                         # frame j -> the sensor's picture drawn at its VSYNC
        n_calls = 0
        t_end_ns = self.key0_ns + int(math.ceil((max_s * NS - self.key0_ns) / 1e7 - 1e-6)) * 10_000_000
        if t_end_ns < 10_000_000: t_end_ns = 10_000_000
        self.t_render = self.t_ctrl = 0.0

        q = []; seq = [0]
        def at(t_ns, prio, fn, *args):
            seq[0] += 1
            heapq.heappush(q, (t_ns, prio, seq[0], fn, args))

        def pose_now(t):
            ch.advance_to(t)
            return ch.x, ch.y, ch.th

        def ms_step(t_ns, k):
            t = t_ns / NS
            x, y, h = pose_now(t)
            world.step(t, x, y, h)
            if t_ns + 1_000_000 <= t_end_ns:
                at(t_ns + 1_000_000, P_STEP, ms_step, k + 1)

        def vsync(t_ns, j):
            t = t_ns / NS
            x, y, h = pose_now(t)
            t0 = time.perf_counter()
            pictures[j] = wf.render(world.view(), x, y, h / DEG, R=self.R)
            self.t_render += time.perf_counter() - t0
            at(t_ns + self.N * FRAME_NS + FRAME_START_NS, P_CALL, deliver, j, t_ns)
            if t_ns + FRAME_NS <= t_end_ns:
                at(t_ns + FRAME_NS, P_VSYNC, vsync, j + 1)

        def deliver(t_ns, j, t_taken_ns):
            nonlocal n_calls
            t = t_ns / NS
            x, y, h = pose_now(t)
            pic = self.lut[pictures.pop(j), self.ch3][self.sy, self.sx]     # RGB565's colours, then 480 x 640, upright
            pic.flags.writeable = False
            n_calls += 1
            view = world.view()
            state["sonar_mm"] = {s["name"]: world.reading_mm(i, x, y, h, view) for i, s in enumerate(w.sonars)}
            state["frame"] = n_calls
            # mission.gif's frames, numbered as world_tb.sv numbers them: from two frames after the camera's last
            # configuration write, which is the second picture here
            if self.out and self.frames_every and n_calls > 1 and (n_calls - 1) % self.frames_every == 0:
                f = os.path.join(self.out, "frames", "cam_%04d.ppm" % (n_calls - 1))
                with open(f, "wb") as fh:
                    fh.write(b"P6\n160 120\n255\n" + np.ascontiguousarray(pic[::4, ::4]).tobytes())
                frames_saved.append((t, f))
            t0 = time.perf_counter()
            res = self.step_fn(pic, t, state)
            self.t_ctrl += time.perf_counter() - t0
            if "report_mm" in state:
                reps = state.pop("report_mm")
                if reps is not None:
                    if len(reps) == 2 and not hasattr(reps[0], "__len__"):
                        reps = [reps]
                    for rx_, ry_ in reps:
                        world.reports.append((t, rx_ / 1000.0, ry_ / 1000.0))
                        self.log("[WORLD @%0.3f s] the design reports a find at (%0.3f, %0.3f) m" % (t, rx_ / 1000.0, ry_ / 1000.0), True)
            if res is not None:
                whole = lambda v: int(-math.floor(-v + 0.5) if v < 0 else math.floor(v + 0.5))   # a fraction: rounded, as the
                l, r = res                                                                       # chassis's firmware does
                self.pwm = (max(-255, min(255, whole(l))), max(-255, min(255, whole(r))))       # beyond 255: chassis_drive's clamp
                if self.send_mode == "on_change" and self.pwm != self.sent:
                    try_send(t_ns)

        def line_of(l, r):
            return '{"T":11,"L":%d,"R":%d}' % (l, r)

        def start_line(t_ns):
            l, r = self.pwm
            text = line_of(l, r)
            self.sent = (l, r)
            n = len(text) + 1
            self.uart_free_ns = t_ns + n * BYTE_NS
            at(t_ns + n * BYTE_NS - BIT_NS // 2, P_RX, receive, l, r, text, t_ns)
            self.n_lines += 1
            if self.send_mode == "on_change":
                at(self.uart_free_ns, P_SEND, uart_free)
                at(t_ns + self.period_ns, P_SEND, heartbeat, self.n_lines)

        def try_send(t_ns):
            if t_ns >= self.uart_free_ns:
                start_line(t_ns)
            else:
                self.pending = True

        def uart_free(t_ns):
            if self.pending and self.pwm != self.sent:
                self.pending = False
                start_line(t_ns)

        def heartbeat(t_ns, n_at):
            if self.n_lines == n_at:          # nothing else started since: the same command again
                try_send(t_ns)

        def periodic(t_ns):
            if t_ns >= self.uart_free_ns:     # chassis_drive starts a command only when the last one is out
                start_line(t_ns)
            if t_ns + self.period_ns <= t_end_ns:
                at(t_ns + self.period_ns, P_SEND, periodic)

        def receive(t_ns, l, r, text, t0_ns):
            t = t_ns / NS
            pl, pr = ch.pwm_of(l), ch.pwm_of(r)
            vl_, vr_ = ch.speed_of_pwm(pl), ch.speed_of_pwm(pr)
            ch.commands += 1
            ch.advance_to(t)
            ch.t_last_cmd = t
            if vl_ != ch.last_l or vr_ != ch.last_r:
                self.log("[UGV02 @%0.6f s] <- %s  PWM left %s%d, right %s%d = left %+0.3f m/s, right %+0.3f m/s: %s" % (
                    t, text, "-" if pl < 0 else "+", abs(pl), "-" if pr < 0 else "+", abs(pr), vl_, vr_, ch.meaning(vl_, vr_)))
            ch.last_l, ch.last_r = vl_, vr_
            world.command_line((11, l, r), t0_ns / NS, text, t)
            if ch.latency <= 0.0:
                ch.apply(t, vl_, vr_)
            else:
                at(t_ns + int(round(ch.latency * NS)), P_RX, lambda tn, a, b: ch.apply(tn / NS, a, b), vl_, vr_)

        def row(t_ns):
            t = t_ns / NS
            x, y, h = pose_now(t)
            view = world.view()
            s1 = last_sonar[0] = world.reading_mm(0, x, y, h, view)
            r_ = {"t_s": t, "x_m": x, "y_m": y, "heading_deg": h / DEG, "v_left": ch.vl, "v_right": ch.vr, "cmd_left": ch.tl, "cmd_right": ch.tr,
                  "target_bearing_deg": world.bearing_deg(target, x, y, h) if target >= 0 else 0.0,
                  "target_range_m": world.range_m(target, x, y, h) if target >= 0 else 0.0,
                  "target_gap_m": world.sonar_gap_m(target, x, y, h) if target >= 0 else 0.0,
                  "sonar_mm": s1, "ledr": int(state.get("ledr", 0))}
            if sonar_cols:
                for i, s in enumerate(w.sonars):
                    mm = s1 if i == 0 else world.reading_mm(i, x, y, h, view)
                    r_["sonar_%s_mm" % s["name"]] = mm
                    r_["sonar_%s_echo_us" % s["name"]] = int(round(2.0 * mm / 0.343)) if mm >= 0 else 38000
            if "probe" in state:
                r_["probe"] = int(state["probe"])
            rows.append(r_)
            for k in world.movers:
                o = w.objects[k]
                objrows.append((t, k, o["name"], o["x"], o["y"], o["z"]))
            if t_ns + 10_000_000 <= t_end_ns:
                at(t_ns + 10_000_000, P_ROW, row)

        done = [False]
        loops = [0]
        last_sonar = [-1]                     # the front sensor's last reading (path.csv's), for the narration

        def tick(t_ns):
            t = t_ns / NS
            x, y, h = pose_now(t)
            world.expect_tick(t, x, y, h, ch.vl, ch.vr)
            loops[0] += 1
            if loops[0] % 50 == 0:
                tg = ""
                if target >= 0:
                    tg = '; "%s" %0.1f deg off, %0.3f m from the lens' % (w.objects[target]["name"], world.bearing_deg(target, x, y, h), world.range_m(target, x, y, h))
                s1 = last_sonar[0]
                self.log("[tb @%0.2f s] robot (%0.3f, %0.3f) heading %0.1f deg, wheels L %0.3f R %0.3f m/s%s; ultrasonic %s" % (
                    t, x, y, h / DEG, ch.vl, ch.vr, tg, "nothing in range" if s1 < 0 else "%d mm" % s1))
            if world.goals and not rd.expect_to_end and world.expect_done(t, x, y, h):
                done[0] = True
                return
            if t_ns + 10_000_000 <= t_end_ns:
                at(t_ns + 10_000_000, P_TICK, tick)

        at(1_000_000, P_STEP, ms_step, 1)
        at(10_000_000, P_ROW, row)
        at(self.key0_ns + 10_000_000, P_TICK, tick)
        at(self.key0_ns + FIRST_FRAME_NS, P_VSYNC, vsync, 0)
        if self.send_mode == "periodic":
            at(self.key0_ns + self.period_ns, P_SEND, periodic)
        else:
            at(self.key0_ns + self.period_ns, P_SEND, heartbeat, 0)
        self.log("[loop] start at (%0.2f, %0.2f) heading %0.1f deg; running for up to %0.1f s; the controller sees each picture %d frame(s) "
                 "after it is taken; commands %s" % (x0, y0, h0, max_s, self.N,
                                                     "every %d ms (chassis_drive)" % (self.period_ns // 1_000_000) if self.send_mode == "periodic"
                                                     else "when they change, and every %d ms (on_change)" % (self.period_ns // 1_000_000)), True)
        t_last = 0
        while q:
            t_ns, prio, _, fn, args = heapq.heappop(q)
            if t_ns > t_end_ns or done[0]:
                if done[0]:
                    break
                continue
            t_last = t_ns
            fn(t_ns, *args)
            if done[0]:
                t_last = t_ns
                break
        t_fin = (t_last if done[0] else t_end_ns) / NS
        x, y, h = pose_now(t_fin)

        res = Result()
        res.rows, res.objects, res.t_end, res.contacts = rows, objrows, t_fin, [(e[0], w.objects[e[1]]["name"], e[2], e[3]) for e in world.ev]
        res.world, res.n_frames = w, n_calls
        self.log("[tb] the end, at %0.2f s: %d pictures to the controller, %d saved for the GIF; the robot drove %0.3f m and turned %0.1f deg; "
                 "final pose (%0.3f, %0.3f) m, heading %0.1f deg" % (t_fin, n_calls, len(frames_saved), ch.odometer, ch.turned / DEG, x, y, h / DEG), True)
        self.log("---------------------------------------------------------------")
        self.log("UGV02 chassis model (Python) at %0.3f s: %d command(s), %d clamped, %d within the deadband, %d heartbeat stop(s)" % (
            t_fin, ch.commands, ch.n_clamped, ch.n_deadband, ch.n_timeouts))
        self.log("  the chassis: %0.3f mm/s per PWM step above a deadband of %d, effective track %0.3f m, lag %0.2f s, latency %0.3f s" % (
            ch.v_per_pwm * 1000.0, ch.deadband, ch.track, ch.tau, ch.latency))
        self.log("---------------------------------------------------------------")
        self.log("[WORLD @%0.3f s] %d contact(s) between the robot and the world%s" % (t_fin, len(world.ev), ":" if world.ev else ""))
        for (te, k, sp, side) in world.ev:
            o = w.objects[k]
            what = "the ball" if o["kind"] == "ball" else "the " + o["sub"] if o["kind"] == "block" else "the walker" if o.get("walker") else "the cylinder"
            self.log('[WORLD @%0.3f s]   at %0.3f s the robot\'s %s touched %s "%s" at %0.2f m/s' % (t_fin, te, side, what, o["name"], sp))
        checks = world.expect_end(t_fin, x, y, h)
        for ok, s in checks:
            self.log(("  ok: " if ok else "FAIL: ") + s, True)
        fails = sum(1 for ok, _ in checks if not ok)
        summary = ("the world file's %d expect line(s)" % len(checks) if checks else
                   "the robot drove %0.2f m and turned %0.1f deg" % (ch.odometer, ch.turned / DEG))
        if fails == 0:
            self.log("PASS: %s (%d checks)" % (summary, len(checks)), True)
        else:
            self.log("FAILED: %d of %d checks: %s" % (fails, len(checks), summary), True)
        res.checks, res.passed = checks, fails == 0
        res.wall_s = time.time() - wall0
        self.log("[loop] %0.2f s of robot time in %0.2f s (%0.2f s a second of robot time: drawing %0.2f s, your controller %0.2f s)" % (
            t_fin, res.wall_s, res.wall_s / max(t_fin, 1e-9), self.t_render, self.t_ctrl), True)
        res.log = self.lines
        if self.out:
            self.write(rows, objrows, frames_saved)
        return res

    def describe(self, max_s, x0, y0, h0):
        w = self.w
        n_vary = len(self.rd.vary)
        self.log("[WORLD @0.000 s] read %s: %d object(s), %d tape(s), %d varied value(s)%s" % (
            self.world_path, len(w.objects), len(w.tapes), n_vary, "" if n_vary == 0 else " (not used: no seed, so the plain values)" if self.seed == 0 else ""))
        hexc = lambda c: "%02x%02x%02x" % tuple(int(v) for v in c)
        for k, o in enumerate(w.objects):
            band = o.get("band")
            bs = ", a band of #%s from %0.2f to %0.2f m up" % (hexc(band[2]), band[0], band[1]) if band else ""
            if o["kind"] == "cyl" and not o.get("walker"):
                self.log('[WORLD @0.000 s]   cylinder %d "%s": centre (%0.2f, %0.2f) m, diameter %0.2f m, height %0.2f m, colour #%s%s%s' % (
                    k, o["name"], o["x"], o["y"], 2 * o["r"], o["top"], hexc(o["rgb"]), bs, "" if o["echo"] else ", no echo"))
            elif o.get("walker"):
                self.log('[WORLD @0.000 s]   walker %d "%s": starts at (%0.2f, %0.2f) m, diameter %0.2f m, height %0.2f m, colour #%s%s; walks at %0.2f m/s '
                         "from %0.2f s, through %d waypoint(s)" % (k, o["name"], o["x"], o["y"], 2 * o["r"], o["top"], hexc(o["rgb"]), bs, o["speed"], o["start"], len(o["path"])))
            elif o["kind"] == "ball":
                self.log('[WORLD @0.000 s]   ball %d "%s": centre (%0.2f, %0.2f) m, %0.3f m up, diameter %0.0f mm, colour #%s' % (
                    k, o["name"], o["x"], o["y"], o["z"], 2000 * o["r"], hexc(o["rgb"])))
        for k, (x0_, y0_, x1_, y1_, tw, rgb) in enumerate(w.tapes):
            self.log("[WORLD @0.000 s]   tape %d: (%0.2f, %0.2f) to (%0.2f, %0.2f) m, %0.0f mm wide, colour #%s" % (k, x0_, y0_, x1_, y1_, tw * 1000, hexc(rgb)))
        cam = w.camera
        self.log("[WORLD @0.000 s]   camera: %0.0f deg wide, %0.2f m high, pitch %0.1f deg, %0.2f m ahead of the turning centre" % (
            cam["hfov_deg"], cam["height"], cam["pitch_deg"], cam["fwd"]))

    def write(self, rows, objrows, frames_saved):
        F = lambda n: os.path.join(self.out, n)
        if rows:
            keys = list(rows[0].keys())
            for r in rows:                     # a probe set part-way: the column for every row
                for k in r:
                    if k not in keys: keys.append(k)
            fmt = {"t_s": "%0.3f", "x_m": "%0.5f", "y_m": "%0.5f", "heading_deg": "%0.3f", "v_left": "%0.4f", "v_right": "%0.4f",
                   "cmd_left": "%0.3f", "cmd_right": "%0.3f", "target_bearing_deg": "%0.3f", "target_range_m": "%0.4f", "target_gap_m": "%0.4f"}
            with open(F("path.csv"), "w") as f:
                f.write(",".join(keys) + "\n")
                for r in rows:
                    f.write(",".join((fmt.get(k, "%d") % r.get(k, 0)) for k in keys) + "\n")
        with open(F("objects.csv"), "w") as f:
            f.write("t_s,k,name,x_m,y_m,z_m\n")
            for t, k, n, x, y, z in objrows:
                f.write("%0.3f,%d,%s,%0.4f,%0.4f,%0.4f\n" % (t, k, n, x, y, z))
        with open(F("frames/frames.csv"), "w") as f:
            f.write("t_s,file\n")
            for t, p in frames_saved:
                f.write("%0.4f,%s\n" % (t, p))
        with open(F("sim.log"), "w") as f:
            f.write("\n".join(self.lines) + "\n")


def run(world, controller, **kw):
    """Run a controller in a world (the command line's options as keywords: max_s, seed, out, latency_frames, send,
    period_ms, key0_ms, pose, target, frames_every, verbose, quiet) and return a Result."""
    return Loop(world, controller, **kw).run()


def main():
    ap = argparse.ArgumentParser(description="The robot in the loop, in Python (tools/LOOP.md).")
    ap.add_argument("world")
    ap.add_argument("--controller", required=True, help="a Python file with step(picture, t_s, state) (or file.py:function)")
    ap.add_argument("--max_s", type=float)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default="loop_run")
    ap.add_argument("--latency_frames", type=int, default=1)
    ap.add_argument("--send", default="periodic", choices=("periodic", "on_change"))
    ap.add_argument("--period_ms", type=float, default=50.0)
    ap.add_argument("--key0_ms", type=float, default=20.0)
    ap.add_argument("--pose")
    ap.add_argument("--target")
    ap.add_argument("--frames_every", type=int, default=4)
    ap.add_argument("--no_plot", action="store_true")
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    pose = None
    if a.pose:
        try:
            pose = tuple(float(v) for v in a.pose.split(","))
            assert len(pose) == 3
        except (ValueError, AssertionError):
            sys.exit("--pose X,Y,DEG: three numbers, metres, metres and degrees")
    res = run(a.world, a.controller, max_s=a.max_s, seed=a.seed, out=a.out, latency_frames=a.latency_frames, send=a.send,
              period_ms=a.period_ms, key0_ms=a.key0_ms, pose=pose, target=a.target, frames_every=a.frames_every, verbose=a.verbose)
    print("[loop] the outputs are in %s/ (path.csv, objects.csv, frames/, sim.log)" % a.out.rstrip("/"), flush=True)
    if not a.no_plot:
        subprocess.run([sys.executable, os.path.join(HERE, "plot_world.py"), a.out])
    sys.exit(0 if res.passed else 1)


if __name__ == "__main__":
    main()
