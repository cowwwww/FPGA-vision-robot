"""Golden model of rtl/vision/line_detector.sv for frame grabs (R7).

Usage:
    python tools/framegrab_golden.py GRAB_DIR [GRAB_DIR ...] [--json OUT.json]
    python tools/framegrab_golden.py --decode DUMP.bin --out GRAB_DIR

--decode turns a raw snapshot (dump.bin) into frame.hex and results.json without
numpy or Pillow, checking the header and CRC as the course tools/grab.py does.
The regression uses it so that it runs wherever Python 3 runs; on the bench,
tcl/grab_jtag.tcl calls the course grab.py, which also writes frame.png.

GRAB_DIR is a folder written by vendor/course_framegrab/tools/grab.py (via
vendor/course_framegrab/tcl/grab_jtag.tcl on the board, or by the simulation
benches): frame.hex (320 x 240 grey, two hex digits a line, row-major) and
results.json (the eight result words robot_core.sv packs into snap_results).

The model reads the grabbed frame and the adaptive state the board judged it
with (the "used" words), recomputes every detector output for that frame and the
adaptive state it leaves for the next frame, and compares them word field by
word field with what the board computed. Exit status 0 only if every grab
matches.

The model is written independently of the RTL from the detector's
specification (line_detector.sv header and V5/V6 change notes): per sampled row,
plain threshold/run counting (bypass or robust off) or robust run closure with
an adaptive per-row threshold. Integer arithmetic only, as the hardware does.

Result word layout (word 0 first; rows r = 0 far, 1 middle, 2 near; bit r of
each 3-bit mask is row r):
    w0      [31:16] frame_id  [15:8] frame threshold input  [2] robust  [1] dark line  [0] frame_good
    w1      [11:9] used_ready  [8:6] next_ready  [5:3] junction  [2:0] row_valid
    w2+r    [31:23] centroid  [22:14] count  [13:6] used auto threshold
    w5+r    [31:24] row mean  [23:16] peak  [15:8] max edge  [7:0] next auto threshold
"""
import argparse
import binascii
import json
import os
import struct
import sys

W, H = 320, 240
ROWS = [(r + 1) * (H // 4) for r in range(3)]      # far, middle, near
MIN_PIXELS, MAX_PIXELS = 2, W // 2
MIN_RUN, MAX_GAP, MIN_CONTRAST, MIN_EDGE = 4, 2, 12, 2
BYPASS_THRESHOLD = 208
MEAN_LOG2 = (W).bit_length() - 1                   # largest power of two <= W
MEAN_X0 = (W - (1 << MEAN_LOG2)) // 2


def load_frame(folder):
    with open(os.path.join(folder, "frame.hex")) as f:
        values = [int(s, 16) for s in f.read().split()]
    if len(values) != W * H:
        raise ValueError(f"{folder}/frame.hex has {len(values)} pixels, expected {W * H} (8-bit grey grab)")
    if max(values) > 255:
        raise ValueError(f"{folder}/frame.hex is not an 8-bit grey grab")
    return [values[y * W:(y + 1) * W] for y in range(H)]


def decode_dump(path, out):
    """dump.bin -> OUT/frame.hex and OUT/results.json (frame_snap MODE 2 layout)."""
    with open(path, "rb") as f:
        data = f.read()
    magic, version, width, height, fmt, n = struct.unpack_from(">4sHHHHH", data, 0)
    if magic != b"GRAB" or version != 1 or fmt != 2 or (width, height) != (W, H):
        raise ValueError(f"{path}: not a {W} x {H} grey snapshot (magic {magic!r}, format {fmt})")
    total = 14 + 4 * n + W * H + 2
    if len(data) < total:
        raise ValueError(f"{path}: {len(data)} bytes, expected {total}")
    crc_sent = struct.unpack_from(">H", data, total - 2)[0]
    crc = binascii.crc_hqx(data[:total - 2], 0xFFFF)
    if crc != crc_sent:
        raise ValueError(f"{path}: CRC 0x{crc:04x}, snapshot says 0x{crc_sent:04x}")
    words = list(struct.unpack_from(f">{n}I", data, 14))
    pixels = data[14 + 4 * n:14 + 4 * n + W * H]
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "frame.hex"), "w") as f:
        f.write("\n".join(f"{p:02x}" for p in pixels) + "\n")
    with open(os.path.join(out, "results.json"), "w") as f:
        json.dump({"results": words, "crc": crc, "source": os.path.basename(path),
                   "decoded_by": "tools/framegrab_golden.py --decode"}, f, indent=1)
    return words, crc


def decode_words(words):
    if len(words) != 8:
        raise ValueError(f"expected 8 result words, got {len(words)}")
    w = words
    d = {
        "frame_id": w[0] >> 16, "frame_threshold": (w[0] >> 8) & 0xFF,
        "robust": (w[0] >> 2) & 1, "dark": (w[0] >> 1) & 1, "frame_good": w[0] & 1,
        "used_ready": (w[1] >> 9) & 7, "next_ready": (w[1] >> 6) & 7,
        "junction": (w[1] >> 3) & 7, "row_valid": w[1] & 7,
        "centroid": [], "count": [], "used_threshold": [],
        "mean": [], "peak": [], "max_edge": [], "next_threshold": [],
    }
    for r in range(3):
        rw, sw = w[2 + r], w[5 + r]
        d["centroid"].append((rw >> 23) & 0x1FF)
        d["count"].append((rw >> 14) & 0x1FF)
        d["used_threshold"].append((rw >> 6) & 0xFF)
        d["mean"].append(sw >> 24)
        d["peak"].append((sw >> 16) & 0xFF)
        d["max_edge"].append((sw >> 8) & 0xFF)
        d["next_threshold"].append(sw & 0xFF)
    return d


def model_row(row, r, state):
    """One sampled row. Returns hits, sums, runs and the row statistics."""
    robust, dark, thr = state["robust"], state["dark"], state["frame_threshold"]
    automatic = robust and not dark and thr == 0
    plain_thr = BYPASS_THRESHOLD if (not robust and not dark and thr == 0) else thr
    used_thr = state["used_threshold"][r]

    def plain_match(g):
        return g < thr if dark else g > plain_thr

    mean = sum(row[MEAN_X0:MEAN_X0 + (1 << MEAN_LOG2)]) >> MEAN_LOG2
    peak = max([min(row[x], row[x - 1], row[x - 2]) for x in range(2, W)] + [0])
    max_edge = max([abs(row[x] - row[x - 1]) for x in range(1, W)] + [0])

    hits = sums = runs = 0
    accepted = []
    if not robust:
        previous = False
        for x, g in enumerate(row):
            m = plain_match(g)
            if m:
                hits += 1
                sums += x
                if not previous:
                    runs += 1
            previous = m
    else:
        nh = ns = ng = 0
        points = []
        for x, g in enumerate(row):
            m = (g > used_thr) if automatic else plain_match(g)
            if m:
                nh += 1; ns += x; ng = 0; points.append(x)
            elif nh:
                ng += 1
            if ng > MAX_GAP or x == W - 1:
                if nh >= MIN_RUN:
                    hits += nh; sums += ns; runs += 1
                    accepted.append(points)
                nh = ns = ng = 0
                points = []
    profile = state.get('follow_profile', 0)
    selected = [x for group in accepted for x in group]
    if profile == 6 and robust and accepted:
        ranked = sorted(accepted, key=len, reverse=True)
        if len(ranked[0]) >= 12 and (len(ranked[1]) if len(ranked)>1 else 0) <= len(ranked[0])//4:
            selected = ranked[0]; hits = len(selected); sums = sum(selected); runs = 1
    contrast_ok = (peak - mean >= MIN_CONTRAST) and (max_edge >= MIN_EDGE)
    valid = ((not automatic) or (state["used_ready"] >> r & 1 and contrast_ok)) \
        and MIN_PIXELS <= hits <= MAX_PIXELS and runs == 1
    junction = runs > 1 or hits > MAX_PIXELS
    centre = sums // hits if hits else None
    if profile == 6:
        if not robust:
            raise ValueError('FOLLOW_PROFILE=6 expects robust pixel processing')
        if selected:
            if (selected[0] == 0) != (selected[-1] == W-1):
                raise ValueError('Clipped stripe needs prior width history, absent from an isolated grab')
            centre = (selected[0] + selected[-1]) // 2
        valid = bool(valid and hits >= MIN_RUN and selected and not (selected[0]==0 and selected[-1]==W-1))
    return {"hits": hits, "sums": sums, "valid": bool(valid), "junction": bool(junction),
            "centroid": centre,
            "mean": mean, "peak": peak, "max_edge": max_edge,
            "next_threshold": (mean + peak) >> 1, "next_ready": bool(contrast_ok)}


def model(frame, board, follow_profile=0):
    """Predict every result field from the frame and the board's input state."""
    state = {k: board[k] for k in ("robust", "dark", "frame_threshold", "used_threshold", "used_ready")}
    state['follow_profile'] = follow_profile
    rows = [model_row(frame[ROWS[r]], r, state) for r in range(3)]
    good = board["frame_good"]
    mask = lambda key: sum((1 << r) for r in range(3) if rows[r][key])
    return {
        "row_valid": mask("valid") if good else 0,
        "junction": mask("junction") if good else 0,
        "count": [x["hits"] for x in rows],
        "centroid": [x['centroid'] for x in rows],
        "mean": [x["mean"] for x in rows], "peak": [x["peak"] for x in rows],
        "max_edge": [x["max_edge"] for x in rows],
        "next_threshold": [x["next_threshold"] for x in rows],
        "next_ready": mask("next_ready") if good else 0,
    }


def compare(board, golden):
    """List of (field, board, golden) for every field that differs."""
    diffs = []
    for key in ("row_valid", "junction", "next_ready"):
        if board[key] != golden[key]:
            diffs.append((key, board[key], golden[key]))
    for key in ("count", "mean", "peak", "max_edge", "next_threshold"):
        for r in range(3):
            if board[key][r] != golden[key][r]:
                diffs.append((f"{key}[{r}]", board[key][r], golden[key][r]))
    for r in range(3):           # a centroid is defined only when the row had matching pixels
        if golden["centroid"][r] is not None and board["centroid"][r] != golden["centroid"][r]:
            diffs.append((f"centroid[{r}]", board["centroid"][r], golden["centroid"][r]))
    return diffs


def check(folder, follow_profile=0):
    with open(os.path.join(folder, "results.json")) as f:
        words = json.load(f)["results"]
    board = decode_words(words)
    frame = load_frame(folder)
    golden = model(frame, board, follow_profile)
    diffs = compare(board, golden)
    if not board["frame_good"]:
        diffs.append(("frame_good", 0, 1))
    return board, golden, diffs


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("grabs", nargs="*")
    ap.add_argument("--json", help="write a per-grab summary here")
    ap.add_argument("--decode", help="decode this dump.bin into --out (frame.hex, results.json) and exit")
    ap.add_argument("--out", help="folder for --decode")
    ap.add_argument('--follow-profile', type=int, choices=(0,6), default=0,
                    help='6 for firmware42/45 board edge-centre and dominant-run selection; 0 for legacy fixtures')
    a = ap.parse_args(argv)
    if a.decode:
        words, crc = decode_dump(a.decode, a.out or os.path.dirname(a.decode))
        print(f"dump OK: {W} x {H} grey, {len(words)} result words, CRC 0x{crc:04x}")
        return 0
    if not a.grabs:
        ap.error("give at least one GRAB_DIR, or --decode DUMP.bin")
    summary, failed = [], 0
    for folder in a.grabs:
        board, golden, diffs = check(folder, a.follow_profile)
        mode = ("robust" if board["robust"] else "bypass") + ("/dark" if board["dark"] else "/bright") + \
               ("/auto" if board["frame_threshold"] == 0 else f"/thr={board['frame_threshold']}")
        status = "SAME" if not diffs else "DIFFERENT"
        failed += bool(diffs)
        print(f"{status}: {folder}: frame {board['frame_id']} {mode} row_valid={board['row_valid']:03b} "
              f"counts={board['count']} centroids={board['centroid']} next_thr={board['next_threshold']}")
        for field, b, g in diffs:
            print(f"    {field}: board {b}, golden model {g}")
        summary.append({"grab": folder, "status": status, "board": board, "golden": golden,
                        "differences": [{"field": f, "board": b, "golden": g} for f, b, g in diffs]})
    if a.json:
        with open(a.json, "w") as f:
            json.dump(summary, f, indent=1)
    print(f"{len(a.grabs) - failed} of {len(a.grabs)} grabs match the golden model")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
