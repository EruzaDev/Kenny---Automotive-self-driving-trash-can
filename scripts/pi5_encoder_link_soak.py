"""Read-only two-board STATUS soak; never arms or sends motor commands."""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import time

try:
    from .pi5_wheel_odom import identify_board, poll, StatusTimeout
except ImportError:
    from pi5_wheel_odom import identify_board, poll, StatusTimeout


def record_delta(old, new):
    """Return newly observed error increments and reset detection."""
    if old is None:
        return None, False
    return (new.errors0 - old.errors0, new.errors1 - old.errors1), new.uptime <= old.uptime


def run(ports, seconds, interval=.05):
    import serial

    if len(ports) != 2 or any(p.parent != Path("/dev/serial/by-path") for p in ports):
        raise ValueError("provide two distinct /dev/serial/by-path links")
    devices = [p.resolve(strict=True) for p in ports]
    if devices[0] == devices[1] or any(
            not p.is_char_device() or not p.name.startswith(("ttyUSB", "ttyACM")) for p in devices):
        raise ValueError("wheel links must resolve to separate USB serial controllers")
    report = {"duration_requested_seconds": seconds, "boards": {}, "events": []}
    with ExitStack() as stack:
        links = []
        for side, path, device in zip(("left", "right"), ports, devices):
            link = serial.Serial(baudrate=115200, timeout=.02, write_timeout=.08, exclusive=True)
            link.port, link.dtr, link.rts = str(device), False, False
            links.append(stack.enter_context(link))
            firmware = identify_board(link)
            if "WATCHDOG_200MS" not in firmware:
                raise RuntimeError(f"{side}: unexpected firmware {firmware}")
            report["boards"][side] = {
                "port": str(path), "firmware": firmware, "good_replies": 0,
                "missed_replies": 0, "max_consecutive_misses": 0,
                "max_reply_ms": 0., "first": None, "last": None,
            }
        states = [None, None]
        misses = [0, 0]
        start = time.monotonic()
        deadline = start + seconds
        while time.monotonic() < deadline:
            cycle = time.monotonic()
            for i, (side, link) in enumerate(zip(("left", "right"), links)):
                row = report["boards"][side]
                request = time.monotonic()
                try:
                    status = poll(link, deadline=request + .09)
                except StatusTimeout as exc:
                    misses[i] += 1
                    row["missed_replies"] += 1
                    row["max_consecutive_misses"] = max(row["max_consecutive_misses"], misses[i])
                    report["events"].append({"seconds": round(time.monotonic()-start, 3),
                                             "board": side, "kind": "missed_status",
                                             "detail": str(exc)})
                    continue
                misses[i] = 0
                row["good_replies"] += 1
                row["max_reply_ms"] = round(max(row["max_reply_ms"],
                                                 (time.monotonic()-request)*1000), 2)
                fields = {"uptime": status.uptime, "counts": [status.c0, status.c1],
                          "errors": [status.errors0, status.errors1],
                          "armed": status.armed, "pwm": [status.pwm0, status.pwm1]}
                if row["first"] is None:
                    row["first"] = fields
                row["last"] = fields
                increments, reset = record_delta(states[i], status)
                if reset or (increments is not None and increments != (0, 0)):
                    report["events"].append({"seconds": round(time.monotonic()-start, 3),
                                             "board": side, "kind": "reset" if reset else "encoder_error",
                                             "error_delta": increments})
                if status.armed or status.pwm0 or status.pwm1:
                    report["events"].append({"seconds": round(time.monotonic()-start, 3),
                                             "board": side, "kind": "unexpected_armed_or_pwm"})
                    report["duration_observed_seconds"] = round(time.monotonic()-start, 2)
                    return report
                states[i] = status
            time.sleep(max(0, cycle + interval - time.monotonic()))
        report["duration_observed_seconds"] = round(time.monotonic()-start, 2)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=90)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("ports", nargs=2, type=Path, metavar="LEFT_RIGHT_BY_PATH")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 5 <= args.seconds <= 900:
        parser.error("seconds must be finite and between 5 and 900")
    try:
        report = run(args.ports, args.seconds)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"Read-only encoder soak failed: {exc}\n")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(f"Read-only report: {args.output}")
    for side, row in report["boards"].items():
        print(f"{side}: {row['good_replies']} replies, {row['missed_replies']} missed, "
              f"maximum reply {row['max_reply_ms']} ms, initial errors "
              f"{row['first']['errors'] if row['first'] else 'none'}", flush=True)
    print(f"Events: {report['events'][:25]}", flush=True)
    if (report["events"] or any(
            row["missed_replies"] or row["first"] is None or any(row["first"]["errors"])
            for row in report["boards"].values())):
        parser.exit(2, "Read-only soak NOT CLEAN; do not use for navigation.\n")


if __name__ == "__main__":
    main()
