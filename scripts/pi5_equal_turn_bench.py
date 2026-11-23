"""One encoder-verified forward turn per wheel, for a supervised raised bench only."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

from scripts.pi5_auto_map_motors import confirmed_stop
from scripts.pi5_esp32_dashboard import KENNY_COUNTS_PER_REV, board_path
from scripts.pi5_left_m1_diagnostic import encoder_sample
from scripts.pi5_nav2_drive import CONTROL_PERIOD, Pair, WheelServo
from scripts.pi5_verify_drive_watchdog import stop
from scripts.pi5_wheel_odom import identify_board, poll


CPR = KENNY_COUNTS_PER_REV
TOLERANCE = round(.05 * CPR)
COAST_ALLOWANCE = round(.015 * CPR)
MAX_SECONDS = 8.
MAX_SAMPLE_GAP = .12
STAGGER = (0., .60, .30, .90)
WHEELS = ("left M1", "left M2", "right M1", "right M2")


def motor_counts(states):
    left, right = states
    return (-left.c0, -left.c1, right.c1, right.c0)


def speed_targets(counts, elapsed, released):
    """Cut PWM near the endpoint, never reverse to correct coast."""
    active = [c for i, c in enumerate(counts) if elapsed >= STAGGER[i] and not released[i]]
    slowest = min(active, default=0)
    targets = []
    for i, count in enumerate(counts):
        if count >= CPR - COAST_ALLOWANCE:
            released[i] = True
        if elapsed < STAGGER[i] or released[i]:
            targets.append(0.)
        else:
            # Reduce the setpoint for a wheel ahead of its peers or near the
            # target, but do not command reverse or keep trying after release.
            targets.append(max(5., min(12., 12. - max(0, count - slowest) / 24.,
                                       (CPR - count) / 13.)))
    return tuple(targets)


def validate_final(counts):
    return (all(abs(count - CPR) <= TOLERANCE for count in counts)
            and max(counts) - min(counts) <= TOLERANCE)


def run_pair(pair, report, clock=time.monotonic, sleep=time.sleep):
    servos = [WheelServo() for _ in WHEELS]
    released = [False] * 4
    initial = None
    try:
        confirmed_stop(pair.links)
        pair.arm()
        previous = pair.write((0, 0, 0, 0))
        initial = motor_counts(previous)
        start = last = clock()
        rpm = (0.,) * 4
        progress = (0,) * 4
        while True:
            sleep(max(0., last + CONTROL_PERIOD - clock()))
            now = clock()
            elapsed, dt = now - start, now - last
            if not 0 < dt <= MAX_SAMPLE_GAP or elapsed >= MAX_SECONDS:
                raise RuntimeError("Control timing or eight-second test deadline exceeded")
            if any(c < -TOLERANCE or c > CPR + TOLERANCE for c in progress):
                raise RuntimeError(f"Unexpected direction or excess travel: {progress}")
            targets = speed_targets(progress, elapsed, released)
            if all(released):
                break
            pwm = []
            for i, servo in enumerate(servos):
                try:
                    pwm.append(servo.update(targets[i], rpm[i], dt, now))
                except RuntimeError as exc:
                    raise RuntimeError(f"{WHEELS[i]}: {exc}") from exc
            states = pair.write(tuple(pwm))
            _, raw_rpm = encoder_sample(states, previous)
            rpm = (*raw_rpm[:2], raw_rpm[3], raw_rpm[2])
            applied = tuple(p for state in states for p in (state.pwm0, state.pwm1))
            if applied != tuple(pwm):
                raise RuntimeError(f"PWM mismatch: commanded {pwm}, reported {applied}")
            progress = tuple(value - origin for value, origin in zip(motor_counts(states), initial))
            report["samples"].append({"seconds": round(elapsed, 3), "counts": progress, "rpm": rpm,
                                      "target_rpm": targets, "commanded_pwm": pwm, "reported_pwm": applied})
            previous, last = states, now
    finally:
        pair.halt()
        confirmed_stop(pair.links)
        final = tuple(poll(link) for link in pair.links)
        if any(s.armed or s.pwm0 or s.pwm1 for s in final):
            raise RuntimeError("Final status did not confirm disarm")
        report["disarmed_at_zero_pwm"] = True
        if initial is not None:
            report["final_counts"] = tuple(value - origin for value, origin in zip(motor_counts(final), initial))
    if not validate_final(report["final_counts"]):
        raise RuntimeError("Final wheel counts did not meet one-turn or inter-wheel tolerance")


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ports", nargs=2, metavar="LEFT_OR_RIGHT_BY_PATH")
    parser.add_argument("--confirm-raised", action="store_true",
                        help="all wheels raised, clear of obstacles, operator at physical motor cutoff")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("requires a current raised-wheel and physical-cutoff confirmation")
    if not args.output.parent.is_dir():
        parser.error("output directory does not exist")
    report = {"wheels": WHEELS, "counts_per_revolution": CPR, "tolerance_counts": TOLERANCE,
              "samples": [], "final_counts": None, "disarmed_at_zero_pwm": False}
    fault = None
    try:
        ports = [board_path(port).resolve(strict=True) for port in args.ports]
        if ports[0].samefile(ports[1]) or any(not p.is_char_device() or
                                             not p.name.startswith(("ttyUSB", "ttyACM")) for p in ports):
            raise RuntimeError("Expected two distinct verified motor-controller USB devices")
        with ExitStack() as stack:
            links = []
            for port in ports:
                link = serial.Serial(baudrate=115200, timeout=.01, write_timeout=.04, exclusive=True)
                link.port, link.dtr, link.rts = str(port), False, False
                links.append(stack.enter_context(link))
                if "WATCHDOG_200MS" not in identify_board(link):
                    raise RuntimeError(f"Unverified firmware watchdog on {port}")
                stack.callback(stop, link)
            print("One-turn bench test: 12 RPM maximum target, 75 PWM ceiling. Keep clear.", flush=True)
            run_pair(Pair(links), report)
    except (OSError, RuntimeError, ValueError) as exc:
        fault = str(exc)
    report["fault"] = fault
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Report: {args.output}")
    if report["final_counts"] is not None:
        print("Final turns:", [round(c / CPR, 3) for c in report["final_counts"]])
    if fault:
        parser.exit(1, f"Bench test blocked/stopped: {fault}\n")
    print("All four wheels met the encoder tolerance and both controllers are disarmed.")


if __name__ == "__main__":
    main()
