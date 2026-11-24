"""Raised-wheel four-motor simultaneous startup pulse at 75 PWM (supply test).

Purpose: check whether the motor supply (XL4016 buck) holds voltage when all
four motors start together. One pulse, max 0.40 s, all four wheels +75 PWM,
stopping early on any fault, wrong direction, uncommanded jump or >30 RPM.
Never run with the wheels touching the floor. No ROS, no autonomy.

  python3 -m scripts.pi5_four_wheel_pulse LEFT_BY_PATH RIGHT_BY_PATH \
      --confirm-raised --output report.json
"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

from scripts.pi5_auto_map_motors import channels, confirmed_stop
from scripts.pi5_esp32_dashboard import KENNY_COUNTS_PER_REV, board_path
from scripts.pi5_nav2_drive import Pair, WheelServo
from scripts.pi5_verify_drive_watchdog import stop
from scripts.pi5_wheel_odom import checked_ticks, identify_board

PWM = (75, 75, 75, 75)  # left M1, left M2, right M1, right M2
PERIOD_S = .05
MAX_PULSE_S = .40
MIN_COUNTS = 8
RPM_LIMIT = 30
SIGNS = (-1, -1, 1, 1)  # raw channel order: left C0, left C1, right C0, right C1
NAMES = ("left rear (L C0)", "left front (L C1)", "right rear (R C0)", "right front (R C1)")
# Command order is (left M1, left M2, right M1, right M2).
# Encoder channel order is (left C0=M1, left C1=M2, right C0=M2, right C1=M1).
CMD_TO_CHAN = (0, 1, 3, 2)


def encoder_sample(states, previous):
    for i, (state, old) in enumerate(zip(states, previous)):
        sign = SIGNS[2*i]
        checked_ticks(state, old, (sign, sign), KENNY_COUNTS_PER_REV, dashboard=True)
    delta = tuple(b - a for a, b in zip(channels(previous), channels(states)))
    rpm = tuple(sign * count * 60000 / (KENNY_COUNTS_PER_REV * (states[i//2].uptime - previous[i//2].uptime))
                for i, (sign, count) in enumerate(zip(SIGNS, delta)))
    return delta, rpm


def observe(pair, trace, clock=time.monotonic, sleep=time.sleep):
    previous = pair.write((0, 0, 0, 0))
    initial = channels(previous)
    start = clock()
    for i in range(1, 9):
        sleep(max(0, start + i * PERIOD_S - clock()))
        elapsed = clock() - start
        if elapsed > MAX_PULSE_S + .015:
            raise RuntimeError("Host missed the bench test deadline")
        duty = PWM if i < 8 and elapsed < MAX_PULSE_S else (0, 0, 0, 0)
        states = pair.write(duty)
        applied = (states[0].pwm0, states[0].pwm1, states[1].pwm0, states[1].pwm1)
        row = {"seconds": round(elapsed, 4), "commanded_pwm": duty, "reported_pwm": applied,
               "delta_from_start": tuple(b-a for a, b in zip(initial, channels(states))),
               "encoder_errors": tuple(e for s in states for e in (s.errors0, s.errors1))}
        trace.append(row)
        if applied != duty:
            raise RuntimeError(f"PWM mismatch: commanded {duty}, firmware reported {applied}")
        delta, rpm = encoder_sample(states, previous)
        row["encoder_rpm"] = tuple(round(v, 2) for v in rpm)
        if any(v < -5 for v in rpm):
            raise RuntimeError("A wheel turned backwards; check SIDE/polarity before any drive")
        if any(abs(v) > RPM_LIMIT for v in rpm):
            raise RuntimeError("Wheel speed reached the 30 RPM bench limit; pulse ended")
        previous = states
        if not any(duty):
            break
    signed = [[s*row["delta_from_start"][k] for row in trace] for k, s in enumerate(SIGNS)]
    return {name: max(v, default=0) >= MIN_COUNTS for name, v in zip(NAMES, signed)}


def spin_revolutions(pair, trace, revolutions=1.0, target_rpm=25.0, max_seconds=8.0,
                     clock=time.monotonic, sleep=time.sleep):
    """Spin all four raised wheels for a bounded number of revolutions at <=75 PWM."""
    if not 0.1 <= revolutions <= 2.0 or not 5.0 <= target_rpm <= 40.0:
        raise ValueError("revolutions must be in [0.1, 2.0] and target_rpm in [5, 40]")
    target_ticks = round(revolutions * KENNY_COUNTS_PER_REV)
    duties = [0.0, 0.0, 0.0, 0.0]
    previous = pair.write((0, 0, 0, 0))
    initial = channels(previous)
    start = last_t = clock()
    step = 0
    while True:
        step += 1
        sleep(max(0, start + step * PERIOD_S - clock()))
        now = clock()
        elapsed, dt = now - start, max(1e-3, now - last_t)
        last_t = now
        prev_signed = tuple(s * (c - c0) for s, c, c0 in zip(SIGNS, channels(previous), initial))
        done = all(t >= target_ticks for t in prev_signed)
        if done or elapsed >= max_seconds:
            duty = (0, 0, 0, 0)
        else:
            last_rpm = trace[-1]["encoder_rpm"] if trace else (0.0, 0.0, 0.0, 0.0)
            cmd = []
            for m_idx, ch_idx in enumerate(CMD_TO_CHAN):
                if prev_signed[ch_idx] >= target_ticks:
                    duties[m_idx] = 0.0
                else:
                    err = target_rpm - last_rpm[ch_idx]
                    step_pwm = max(-200.0, min(200.0, 6.0 * err)) * dt
                    duties[m_idx] = max(0.0, min(75.0, duties[m_idx] + step_pwm))
                cmd.append(round(duties[m_idx]))
            duty = tuple(cmd)
        states = pair.write(duty)
        applied = (states[0].pwm0, states[0].pwm1, states[1].pwm0, states[1].pwm1)
        delta_start = tuple(b - a for a, b in zip(initial, channels(states)))
        row = {"seconds": round(elapsed, 4), "commanded_pwm": duty, "reported_pwm": applied,
               "delta_from_start": delta_start,
               "encoder_errors": tuple(e for s in states for e in (s.errors0, s.errors1))}
        trace.append(row)
        if applied != duty:
            raise RuntimeError(f"PWM mismatch: commanded {duty}, firmware reported {applied}")
        _, rpm = encoder_sample(states, previous)
        row["encoder_rpm"] = tuple(round(v, 2) for v in rpm)
        if any(v < -5 for v in rpm):
            raise RuntimeError("A wheel turned backwards; check SIDE/polarity before any drive")
        if any(abs(v) > 65.0 for v in rpm):
            raise RuntimeError("Wheel speed exceeded 65 RPM bench ceiling; stopped")
        previous = states
        if done:
            break
        if elapsed >= max_seconds:
            raise RuntimeError("Timed out before all four wheels completed the target rotation")
    final_signed = tuple(s * (c - c0) for s, c, c0 in zip(SIGNS, channels(previous), initial))
    return {name: ticks for name, ticks in zip(NAMES, final_signed)}


def run_test(ports, report, *, revolutions=None):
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
        pair = Pair(links, drive_cap=75)
        try:
            pair.halt()
            confirmed_stop(links)
            pair.arm()
            if revolutions is None:
                print("ALL FOUR wheels: one brief pulse, maximum 75 PWM. Watch wheels and meter.", flush=True)
                report["moved"] = observe(pair, report["samples"])
            else:
                print(f"ALL FOUR wheels: {revolutions} revolution(s) at 15 RPM, max 75 PWM.", flush=True)
                report["final_ticks"] = spin_revolutions(pair, report["samples"], revolutions=revolutions)
        finally:
            pair.halt()
            confirmed_stop(links)
            report["both_disarmed_and_settled"] = True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ports", nargs=2, metavar="LEFT_THEN_RIGHT_BY_PATH")
    parser.add_argument("--confirm-raised", action="store_true",
                        help="confirm all wheels are clear and a person is at the physical motor cutoff")
    parser.add_argument("--revolutions", type=float, default=None,
                        help="if set (0.1..2.0), spin each raised wheel this many revolutions at 15 RPM")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("raise all driven wheels and confirm the physical cutoff is accessible")
    report = {"ports_left_right": args.ports, "pwm": PWM, "revolutions": args.revolutions,
              "moved": None, "final_ticks": None,
              "both_disarmed_and_settled": False, "samples": []}
    error = None
    try:
        run_test(args.ports, report, revolutions=args.revolutions)
    except (OSError, RuntimeError, ValueError) as exc:
        error = str(exc)
    report["fault"] = error
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Report: {args.output}")
    if report["both_disarmed_and_settled"]:
        print("Both boards confirmed disarmed at zero PWM.")
    if error:
        print(f"Stopped: {error}")
    return 1 if error and "bench limit" not in error else 0


if __name__ == "__main__":
    raise SystemExit(main())
