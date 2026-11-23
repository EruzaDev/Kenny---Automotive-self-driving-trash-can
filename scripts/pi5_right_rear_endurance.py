"""Repeat bounded right-rear (right M2/C0) raised-wheel pulses and check errors.

No speed servo: an earlier 10 RPM test cut PWM after 18 RPM and falsely
reported a stalled wheel. This checks the encoder under repeated physical
motion, not under loaded or autonomous driving.
"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

try:
    from .pi5_auto_map_motors import map_one
    from .pi5_nav2_drive import Pair
    from .pi5_verify_drive_watchdog import stop
    from .pi5_wheel_odom import identify_board, poll
except ImportError:
    from pi5_auto_map_motors import map_one
    from pi5_nav2_drive import Pair
    from pi5_verify_drive_watchdog import stop
    from pi5_wheel_odom import identify_board, poll


def check_between(before, after, result):
    """One pulse must move only right rear, without resets or new errors."""
    if result["motor"] != "right_m2" or result["encoder"] != "right_c0" or (
            result["encoder_sign_for_positive_pwm"] != 1):
        raise RuntimeError("right rear did not map to right C0 with expected sign")
    for side, (old, new) in enumerate(zip(before, after)):
        if new.uptime <= old.uptime:
            raise RuntimeError(f"board {side} restarted during a pulse")
        if (new.errors0, new.errors1) != (old.errors0, old.errors1):
            raise RuntimeError(f"board {side} encoder error counter changed")
        if new.armed or new.pwm0 or new.pwm1:
            raise RuntimeError(f"board {side} failed to stop at zero PWM")
    if max(abs(after[0].c0 - before[0].c0), abs(after[0].c1 - before[0].c1),
           abs(after[1].c1 - before[1].c1)) > 8:
        raise RuntimeError("an unselected wheel encoder moved")
    if after[1].c0 - before[1].c0 < 8:
        raise RuntimeError("right rear C0 failed to record at least 8 ticks")


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm-raised", action="store_true",
                        help="all wheels raised, motor power ON, operator at physical cutoff")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("ports", nargs=2, type=Path, metavar="LEFT_RIGHT_BY_PATH")
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("requires a current raised-wheel, power-ON, physical-cutoff confirmation")
    report = {"wheel": "right rear", "requested_pulses": 12,
              "pulses": [], "stopped_disarmed": False, "fault": None}
    try:
        if any(p.parent != Path("/dev/serial/by-path") for p in args.ports):
            raise RuntimeError("use verified left/right by-path ESP32 links")
        devices = [p.resolve(strict=True) for p in args.ports]
        if devices[0] == devices[1] or any(
                not p.is_char_device() or not p.name.startswith(("ttyUSB", "ttyACM")) for p in devices):
            raise RuntimeError("two distinct USB wheel links required")
        with ExitStack() as stack:
            links = []
            for device in devices:
                link = serial.Serial(baudrate=115200, timeout=.01, write_timeout=.04, exclusive=True)
                link.port, link.dtr, link.rts = str(device), False, False
                links.append(stack.enter_context(link))
                if "WATCHDOG_200MS" not in identify_board(link):
                    raise RuntimeError(f"watchdog firmware not verified on {device}")
                stack.callback(stop, link)
            pair = Pair(links, bench_wheel=3)
            try:
                pair.halt()
                previous = tuple(poll(link) for link in links)
                if any(s.armed or s.pwm0 or s.pwm1 or s.errors0 or s.errors1 for s in previous):
                    raise RuntimeError("board not disarmed or encoder errors already present")
                for i in range(12):
                    # map_one caps one-motor PWM at 140 for <=450 ms,
                    # requires encoder motion, and stops/settles both boards.
                    result = map_one(pair, 3)
                    current = tuple(poll(link) for link in links)
                    check_between(previous, current, result)
                    report["pulses"].append({
                        "index": i + 1, "ticks": current[1].c0 - previous[1].c0,
                        "right_errors": [current[1].errors0, current[1].errors1]})
                    previous = current
                    print(f"Right rear pulse {i + 1}/12: {report['pulses'][-1]['ticks']} ticks; "
                          "no new errors", flush=True)
                    time.sleep(.35)
            finally:
                pair.halt()
                final = tuple(poll(link) for link in links)
                if any(s.armed or s.pwm0 or s.pwm1 for s in final):
                    raise RuntimeError("STOP did not confirm disarmed zero PWM")
                report["stopped_disarmed"] = True
                report["final_errors"] = [[s.errors0, s.errors1] for s in final]
    except (OSError, RuntimeError, ValueError) as exc:
        report["fault"] = str(exc)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2), flush=True)
    if report["fault"]:
        parser.exit(1, f"Right-rear pulse check stopped: {report['fault']}\n")


if __name__ == "__main__":
    main()
