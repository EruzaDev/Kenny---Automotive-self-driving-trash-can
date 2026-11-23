"""Check the two flashed ESP32 watchdogs with zero PWM only; raised-wheel bench use."""
import argparse
from contextlib import ExitStack, suppress
from pathlib import Path
import time

if __package__:
    from .pi5_wheel_odom import identify_board, poll
else:
    from pi5_wheel_odom import identify_board, poll


def zero_status(link):
    status = poll(link)
    if status.pwm0 or status.pwm1:
        raise RuntimeError(f"{link.port}: unexpected nonzero PWM during zero-only test")
    return status


def stop(link):
    with suppress(OSError):
        link.write(b"STOP\n")


def check_board(link, clock=time.monotonic, sleep=time.sleep):
    try:
        link.write(b"STOP\n")
        status = zero_status(link)
        if status.armed:
            raise RuntimeError(f"{link.port}: STOP did not disarm")
        link.write(b"ARM\n")
        status = zero_status(link)
        if not status.armed:
            raise RuntimeError(f"{link.port}: ARM did not enter the confirmed zero-PWM state")
        # Do not accept duty, speed, or arbitrary commands from any caller.
        link.write(b"P 1 0 0\n")
        start = clock()
        status = zero_status(link)
        if not status.armed or status.sequence != 1:
            raise RuntimeError(f"{link.port}: zero-PWM command was not acknowledged")
        while clock() - start < 0.35:
            before = status.uptime
            status = zero_status(link)
            elapsed = clock() - start
            if status.uptime < before:
                raise RuntimeError(f"{link.port}: board reset; not evidence of watchdog operation")
            if not status.armed:
                if not 0.12 <= elapsed <= 0.35:
                    raise RuntimeError(f"{link.port}: disarmed after {elapsed:.3f} s; outside watchdog test window")
                return elapsed
            sleep(0.015)
        raise RuntimeError(f"{link.port}: watchdog did not disarm within 350 ms")
    finally:
        stop(link)


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ports", nargs=2, metavar="PORT", help="verified wheel by-path links in left/right order")
    parser.add_argument("--confirm-raised", action="store_true",
                        help="confirm the driven wheels are clear, motor power is OFF and the cutoff is accessible")
    args = parser.parse_args()
    if not args.confirm_raised:
        parser.error("disconnect motor power, raise all driven wheels, and confirm with --confirm-raised")
    try:
        ports = [Path(name) for name in args.ports]
        if any(path.parent != Path("/dev/serial/by-path") for path in ports):
            raise RuntimeError("use the two verified /dev/serial/by-path wheel-controller links")
        devices = [path.resolve(strict=True) for path in ports]
        if any(not dev.is_char_device() or not dev.name.startswith(("ttyUSB", "ttyACM")) for dev in devices):
            raise RuntimeError("both links must resolve to USB serial devices")
        if devices[0].samefile(devices[1]):
            raise RuntimeError("the two links must identify different devices")
        with ExitStack() as stack:
            links = []
            for device in devices:
                link = serial.Serial(baudrate=115200, timeout=0.035, write_timeout=0.1, exclusive=True)
                link.port = str(device)
                link.dtr = link.rts = False
                links.append(stack.enter_context(link))
            for link in links:
                firmware = identify_board(link)
                if "WATCHDOG_200MS" not in firmware:
                    raise RuntimeError(f"{link.port}: board did not advertise the expected watchdog")
            for link in links:
                stack.callback(stop, link)
            for link in links:  # Establish both boards disarmed before checking either.
                link.write(b"STOP\n")
                if zero_status(link).armed:
                    raise RuntimeError(f"{link.port}: failed to establish disarmed state")
            for side, link in zip(("left", "right"), links):
                elapsed = check_board(link)
                print(f"{side}: zero-PWM watchdog disarmed after {elapsed * 1000:.0f} ms", flush=True)
            if any(zero_status(link).armed for link in links):
                raise RuntimeError("did not confirm final disarm on both boards")
    except (RuntimeError, OSError) as exc:
        parser.exit(1, f"Drive watchdog check stopped: {exc}\n")
    except KeyboardInterrupt:
        return 130
    print("Both boards confirmed disarmed at zero PWM. No nonzero command was sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
