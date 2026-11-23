"""Raised-wheel Left M1 startup test at 75 PWM. No ROS or autonomous goal."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

from scripts.pi5_auto_map_motors import channels, confirmed_stop
from scripts.pi5_esp32_dashboard import KENNY_COUNTS_PER_REV, board_path
from scripts.pi5_nav2_drive import Pair
from scripts.pi5_verify_drive_watchdog import stop
from scripts.pi5_wheel_odom import checked_ticks, identify_board


PWM = (75, 0, 0, 0)
PERIOD_S = .05
MAX_PULSE_S = .40
MIN_COUNTS = 8
RPM_LIMIT = 30
SIGNS = (-1, -1, 1, 1)  # Raw status channel order, not physical motor order.


def encoder_sample(states, previous):
    for i, (state, old) in enumerate(zip(states, previous)):
        sign = SIGNS[2*i]
        checked_ticks(state, old, (sign, sign), KENNY_COUNTS_PER_REV, dashboard=True)
    delta = tuple(b - a for a, b in zip(channels(previous), channels(states)))
    rpm = tuple(sign * count * 60000 / (KENNY_COUNTS_PER_REV * (states[i//2].uptime - previous[i//2].uptime))
                for i, (sign, count) in enumerate(zip(SIGNS, delta)))
    return delta, rpm


def observe(pair, trace, clock=time.monotonic, sleep=time.sleep):
    """Issue only zero and Left M1 +75, stopping early on a fault or deadline."""
    previous = pair.write((0, 0, 0, 0))
    initial = channels(previous)
    start = clock()
    for i in range(1, 9):
        sleep(max(0, start + i * PERIOD_S - clock()))
        elapsed = clock() - start
        # The final sample is taken with zero commanded; no nonzero refresh
        # can extend the pulse past the normal end-of-test boundary.
        if elapsed > MAX_PULSE_S + .015:
            raise RuntimeError("Host missed the bench test deadline")
        duty = PWM if i < 8 and elapsed < MAX_PULSE_S else (0, 0, 0, 0)
        states = pair.write(duty)
        applied = (states[0].pwm0, states[0].pwm1, states[1].pwm0, states[1].pwm1)
        row = {"seconds": round(elapsed, 4), "sequence": states[0].sequence,
               "commanded_pwm": duty, "reported_pwm": applied,
               "counts": channels(states),
               "delta_from_start": tuple(b-a for a, b in zip(initial, channels(states))),
               "encoder_errors": tuple(e for s in states for e in (s.errors0, s.errors1))}
        trace.append(row)
        if applied != duty:
            raise RuntimeError(f"PWM mismatch: commanded {duty}, firmware reported {applied}")
        delta, rpm = encoder_sample(states, previous)
        row.update(interval_count_change=delta, encoder_rpm=tuple(round(v, 2) for v in rpm))
        if any(abs(v) > 3 for v in row["delta_from_start"][1:]):
            raise RuntimeError("An uncommanded encoder changed; check wiring or motion")
        if rpm[0] < -5 or any(abs(speed) > RPM_LIMIT for speed in rpm):
            raise RuntimeError("Encoder direction or speed outside the bench limit")
        previous = states
        if not any(duty):
            break
    return max((-row["delta_from_start"][0] for row in trace), default=0) >= MIN_COUNTS


def run_test(ports, report):
    import serial

    paths = [board_path(port).resolve(strict=True) for port in ports]
    if paths[0].samefile(paths[1]) or any(not p.is_char_device() or
                                         not p.name.startswith(("ttyUSB", "ttyACM")) for p in paths):
        raise RuntimeError("Use two distinct verified USB wheel-controller paths, left then right")
    with ExitStack() as stack:
        links = []
        for path in paths:
            link = serial.Serial(baudrate=115200, timeout=.01, write_timeout=.04, exclusive=True)
            link.port, link.dtr, link.rts = str(path), False, False
            links.append(stack.enter_context(link))
            if "WATCHDOG_200MS" not in identify_board(link):
                raise RuntimeError(f"Unexpected wheel firmware on {path}")
            stack.callback(stop, link)
        # Keep the normal 75 cap, not the mapper's 140 PWM single-wheel profile.
        pair = Pair(links, drive_cap=75)
        try:
            pair.halt()
            confirmed_stop(links)
            pair.arm()
            print("Left M1 only: one brief pulse, maximum 75 PWM. Watch the wheel and meter.", flush=True)
            report["encoder_movement_detected"] = observe(pair, report["samples"])
        finally:
            pair.halt()
            confirmed_stop(links)
            report["both_disarmed_and_settled"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ports", nargs=2, metavar="LEFT_OR_RIGHT_BY_PATH")
    parser.add_argument("--confirm-raised", action="store_true",
                        help="confirm all wheels are clear and a person is at the physical motor cutoff")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("raise all driven wheels and confirm the physical cutoff is accessible")
    report = {
        "ports_left_right": args.ports, "counts_per_wheel_rev": KENNY_COUNTS_PER_REV,
        "raw_channel_order": ("left C0", "left C1", "right C0", "right C1"),
        "command_order": ("left M1", "left M2", "right M1", "right M2"),
        "encoder_movement_detected": None, "both_disarmed_and_settled": False,
        "physical_wheel_motion": None, "driver_output_voltage": None,
        "external_measurements_required": "Observe the wheel and measure left driver VS–GND and OUT1–OUT2.",
        "samples": [],
    }
    error = None
    try:
        run_test(args.ports, report)
    except (OSError, RuntimeError, ValueError) as exc:
        error = str(exc)
    report["fault"] = error
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Report: {args.output}")
    if report["both_disarmed_and_settled"]:
        print("Both boards confirmed disarmed at zero PWM, encoder counts settled.")
    if error:
        parser.exit(1, f"Diagnostic stopped: {error}\n")
    if not report["encoder_movement_detected"]:
        print("Less than 8 forward counts. Startup at 75 PWM not demonstrated.")
        return 2
    print("At least 8 forward encoder counts. Physical wheel motion still needs visual confirmation.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
