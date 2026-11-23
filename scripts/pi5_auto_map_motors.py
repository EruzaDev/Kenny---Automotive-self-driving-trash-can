"""Identify each motor's encoder channel with bounded, raised-wheel tests.

Physical direction and loaded floor-drive calibration cannot be inferred from
encoder counts alone. Never run with the wheels touching the floor.
"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

if __package__:
    from .pi5_nav2_drive import Pair
    from .pi5_verify_drive_watchdog import check_board, stop
    from .pi5_wheel_odom import identify_board, poll
else:
    from pi5_nav2_drive import Pair
    from pi5_verify_drive_watchdog import check_board, stop
    from pi5_wheel_odom import identify_board, poll


WHEELS = ("left_m1", "left_m2", "right_m1", "right_m2")
CHANNELS = ("left_c0", "left_c1", "right_c0", "right_c1")
COUNTS_PER_REV = 1320
MIN_TICKS = 8
MAX_RPM = 90


def channels(states):
    left, right = states
    return (left.c0, left.c1, right.c0, right.c1)


def validate_status(states, old, duty, motor):
    for current, previous in zip(states, old):
        dt = current.uptime - previous.uptime
        if not 0 < dt <= 150:
            raise RuntimeError("wheel telemetry late or board restarted")
        if (current.errors0, current.errors1) != (previous.errors0, previous.errors1):
            raise RuntimeError("encoder error count changed")
        for step in (current.c0 - previous.c0, current.c1 - previous.c1):
            if abs(step) * 60000 / (dt * COUNTS_PER_REV) > MAX_RPM:
                raise RuntimeError("wheel exceeded mapping speed limit")
    if any(not state.armed for state in states):
        raise RuntimeError("wheel board disarmed during test")
    actual = (states[0].pwm0, states[0].pwm1, states[1].pwm0, states[1].pwm1)
    if actual != tuple(duty if i == motor else 0 for i in range(4)):
        raise RuntimeError(f"unexpected PWM feedback: {actual}")


def identify_motion(initial, current, motor):
    delta = tuple(b - a for a, b in zip(channels(initial), channels(current)))
    changed = [(i, v) for i, v in enumerate(delta) if abs(v) >= MIN_TICKS]
    if len(changed) > 1:
        raise RuntimeError(f"{WHEELS[motor]}: more than one encoder moved; deltas {dict(zip(CHANNELS, delta))}")
    candidates = [i for i, v in enumerate(delta) if abs(v) > 3]
    if len(candidates) > 1 or any(i // 2 != motor // 2 for i in candidates):
        raise RuntimeError(f"{WHEELS[motor]}: unselected encoder moved; deltas {dict(zip(CHANNELS, delta))}")
    if not changed:
        return None, delta
    channel, count = changed[0]
    if channel // 2 != motor // 2:
        raise RuntimeError(f"{WHEELS[motor]}: encoder moved on the other board; "
                           f"deltas {dict(zip(CHANNELS, delta))}")
    return (channel, 1 if count > 0 else -1), delta


def confirmed_stop(links, sleep=time.sleep):
    """After STOP, require disarmed zero PWM and settled counts on both boards."""
    previous = tuple(poll(link) for link in links)
    deadline = time.monotonic() + 1.
    while time.monotonic() < deadline:
        sleep(.15)
        current = tuple(poll(link) for link in links)
        if any(state.armed or state.pwm0 or state.pwm1 for state in current):
            raise RuntimeError("STOP did not disarm both boards at zero PWM")
        if channels(current) == channels(previous):
            return
        previous = current
    raise RuntimeError("encoders did not settle after STOP")


def map_one(pair, motor, sleep=time.sleep):
    """One bounded attempt, 100/120/140 PWM, other three channels at zero."""
    links = pair.links
    pair.bench_wheel = motor
    pair.halt()
    confirmed_stop(links, sleep)
    found = None
    try:
        pair.arm()
        initial = previous = tuple(poll(link) for link in links)
        started = time.monotonic()
        print(f"Testing {WHEELS[motor]} alone; cap 140 PWM / 450 ms", flush=True)
        for duty in (100, 120, 140, 140, 140):
            if time.monotonic() - started >= .45:
                raise RuntimeError("single-motor pulse exceeded 450 ms")
            request = tuple(duty if i == motor else 0 for i in range(4))
            states = pair.write(request)
            validate_status(states, previous, duty, motor)
            try:
                found, delta = identify_motion(initial, states, motor)
            except RuntimeError as exc:
                raise RuntimeError(f"at {duty} PWM: {exc}") from exc
            previous = states
            if found:
                break
            sleep(.035)
    finally:
        pair.halt()
    confirmed_stop(links, sleep)
    final = tuple(poll(link) for link in links)
    found, delta = identify_motion(initial, final, motor)
    if not found:
        raise RuntimeError(f"{WHEELS[motor]} did not produce {MIN_TICKS} ticks at or below 140 PWM")
    return {"motor": WHEELS[motor], "encoder": CHANNELS[found[0]],
            "encoder_sign_for_positive_pwm": found[1],
            "ticks_after_stop": delta[found[0]]}


def map_all(pair, sleep=time.sleep):
    results = []
    for motor in range(4):
        result = map_one(pair, motor, sleep)
        if result["encoder"] in {entry["encoder"] for entry in results}:
            raise RuntimeError("two motors mapped to one encoder; aborting")
        results.append(result)
    if {entry["encoder"] for entry in results} != set(CHANNELS):
        raise RuntimeError("not all four encoder channels were identified")
    return results


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm-raised", action="store_true",
                        help="operator confirms all four wheels clear of floor and cutoff within reach")
    parser.add_argument("--output", type=Path, help="write mapping JSON only after all four pass")
    parser.add_argument("ports", nargs=2, type=Path, metavar="LEFT_OR_RIGHT_BY_PATH")
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("a current operator confirmation that all four wheels are raised is required")
    try:
        if any(path.parent != Path("/dev/serial/by-path") for path in args.ports):
            raise RuntimeError("use verified /dev/serial/by-path ports in left, right order")
        devices = [path.resolve(strict=True) for path in args.ports]
        if (devices[0] == devices[1] or any(not d.is_char_device() or
            not d.name.startswith(("ttyUSB", "ttyACM")) for d in devices)):
            raise RuntimeError("expected two distinct USB wheel boards")
        with ExitStack() as stack:
            links = []
            for device in devices:
                link = serial.Serial(baudrate=115200, timeout=.01, write_timeout=.04, exclusive=True)
                link.port = str(device)
                link.dtr = link.rts = False
                links.append(stack.enter_context(link))
                if "WATCHDOG_200MS" not in identify_board(link):
                    raise RuntimeError("board lacks verified 200 ms watchdog")
                stack.callback(stop, link)
                stop(link)
            for link in links:
                check_board(link)
            pair = Pair(links)
            try:
                results = map_all(pair)
            finally:
                pair.halt()
                confirmed_stop(links)
        output = {"ports": list(map(str, args.ports)), "raised_wheel_only": True,
                  "physical_forward_verified": False, "results": results}
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(output, indent=2) + "\n")
        print(json.dumps(output, indent=2))
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"Automatic motor mapping stopped: {exc}\n")


if __name__ == "__main__":
    main()
