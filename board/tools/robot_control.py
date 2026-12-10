"""Control V34 through the existing USB-Blaster; no serial adapter required."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

HERE = Path(__file__).resolve().parent
RESULT_MARKER = "ROBOT_CONTROL_RESULT "


def parse_arguments(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""Commands:
  status                       Read controls and available diagnostic probes
  key N [milliseconds]         Press KEY0..KEY3 (default 200 ms)
  start [milliseconds]         Press KEY2; ordinary driving continues afterward
  stop                         Stop immediately and keep manual hold
  reverse [milliseconds] [speed]
                               Operator diagnostic only; default 200 ms, speed 80

Durations: 10..1000 ms in multiples of 10; reverse speed: 1..120.
Reverse brakes for 100 ms first and then stops automatically in the FPGA.
Reverse is never part of the autonomous mission and is never retried automatically.
Physical SW9 and stop conditions still apply. KEY0 reconfigures the camera.
Examples: robot_control.py status
          robot_control.py reverse 300 80
          robot_control.py key 3
          robot_control.py --json status
""",
    )
    parser.add_argument("command", choices=("status", "key", "start", "stop", "reverse"))
    parser.add_argument("values", nargs="*", help=argparse.SUPPRESS)
    parser.add_argument("--hardware", help="exact cable name, required if target is ambiguous")
    parser.add_argument("--device", help="exact FPGA device name")
    parser.add_argument("--quartus-stp", help="quartus_stp executable (also QUARTUS_STP environment variable)")
    parser.add_argument("--json", action="store_true", help="print only the machine-readable result")
    args = parser.parse_intermixed_args(argv)

    def integer(text, label, minimum, maximum):
        if not text.isascii() or not text.isdecimal():
            parser.error(f"{label} must be a decimal integer")
        value = int(text)
        if not minimum <= value <= maximum:
            parser.error(f"{label} must be {minimum}..{maximum}")
        return value

    args.duration_ms = 0
    args.speed = 0
    args.key = None
    values = args.values
    if args.command in ("status", "stop"):
        if values:
            parser.error(f"{args.command} does not accept positional arguments")
    elif args.command in ("key", "start"):
        if args.command == "start":
            values = ["2", *values]
        if not 1 <= len(values) <= 2:
            parser.error("use key N [milliseconds]")
        args.key = integer(values[0], "KEY", 0, 3)
        args.duration_ms = integer(values[1], "milliseconds", 10, 1000) if len(values) == 2 else 200
    else:
        if len(values) > 2:
            parser.error("use reverse [milliseconds] [speed]")
        args.duration_ms = integer(values[0], "milliseconds", 10, 1000) if values else 200
        args.speed = integer(values[1], "speed", 1, 120) if len(values) == 2 else 80
    if args.duration_ms % 10:
        parser.error("milliseconds must be a multiple of 10")
    return args


def tcl_arguments(args):
    values = []
    for name in ("hardware", "device"):
        value = getattr(args, name)
        if value is not None:
            values.extend(["--" + name, value])
    if args.command in ("key", "start"):
        values.extend(["key", str(args.key), str(args.duration_ms)])
    elif args.command == "reverse":
        values.extend(["reverse", str(args.duration_ms), str(args.speed)])
    else:
        values.append(args.command)
    return values


def locate_quartus(explicit=None):
    configured = explicit or os.environ.get("QUARTUS_STP")
    if configured:
        executable = shutil.which(configured) or (configured if Path(configured).is_file() else None)
        if executable:
            return str(executable)
        raise FileNotFoundError(f"quartus_stp not found at configured path: {configured}")
    candidates = [shutil.which("quartus_stp"), shutil.which("quartus_stp.exe")]
    root = os.environ.get("QUARTUS_ROOTDIR")
    if root:
        candidates.extend(str(Path(root) / folder / "quartus_stp.exe") for folder in ("bin64", "bin"))
    candidates.extend((
        r"C:\intelFPGA_lite\18.1\quartus\bin64\quartus_stp.exe",
        r"C:\intelFPGA\18.1\quartus\bin64\quartus_stp.exe",
    ))
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return candidate
    raise FileNotFoundError("quartus_stp was not found; use --quartus-stp or set QUARTUS_STP")


def parse_result(output):
    matches = [line[len(RESULT_MARKER):] for line in output.splitlines() if line.startswith(RESULT_MARKER)]
    if len(matches) != 1:
        raise ValueError("Quartus did not return exactly one control result")
    result = json.loads(matches[0])
    if not isinstance(result, dict) or type(result.get("ok")) is not bool:
        raise ValueError("Invalid control result from Quartus")
    return result


def run(args):
    executable = locate_quartus(args.quartus_stp)
    command = [executable, "-t", str(HERE / "control_board.tcl"), *tcl_arguments(args)]
    try:
        completed = subprocess.run(command, cwd=HERE.parents[1], capture_output=True, text=True,
                                   encoding="utf-8", errors="replace", timeout=45, check=False)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("Quartus timed out; a committed bounded action still expires in FPGA hardware. Read status before continuing") from exc
    combined = completed.stdout + "\n" + completed.stderr
    try:
        result = parse_result(combined)
    except (ValueError, json.JSONDecodeError) as exc:
        tail = "\n".join(combined.strip().splitlines()[-12:])
        raise RuntimeError(f"{exc}\n{tail}".strip()) from exc
    if completed.returncode and result["ok"]:
        raise RuntimeError(f"Quartus exited with code {completed.returncode} after reporting success")
    return result


def display(result, as_json=False):
    if as_json:
        print(json.dumps(result, ensure_ascii=False, separators=(",", ":")))
        return
    if not result["ok"]:
        print(f"ERROR: {result['error']}", file=sys.stderr)
        return
    ctrl = result["ctrl"]
    print(f"{result['command']}: acknowledged; {result['hardware']} / {result['device']}")
    print(f"V{ctrl['version']} seq={ctrl['ack_seq']} busy={ctrl['busy']} error={ctrl['error']} "
          f"manual_hold={ctrl['manual_hold']} reverse={ctrl['reverse_active']} "
          f"virtual_keys=0x{ctrl['virtual_keys']:X}")
    print(f"stopped={ctrl['stopped']} inhibited={ctrl['transport_inhibit']} "
          f"physical_blocked={ctrl['physical_blocked']} camera_ready={ctrl['cfg_done']} "
          f"hard_inhibited={ctrl['hard_inhibited']}")
    print(f"Sent speed estimates: left={ctrl['sent_left_mmps']} right={ctrl['sent_right_mmps']} mm/s")
    for name, value in result.get("probes", {}).items():
        print(f"{name}={value}")
    for name, message in result.get("probe_errors", {}).items():
        print(f"{name}: {message}")


def main(argv=None):
    args = parse_arguments(argv)  # Validate everything before discovering tools or touching hardware.
    try:
        result = run(args)
    except (OSError, RuntimeError) as exc:
        result = {"ok": False, "error": str(exc)}
    display(result, args.json)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
