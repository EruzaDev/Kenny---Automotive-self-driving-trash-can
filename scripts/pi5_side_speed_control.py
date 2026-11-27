#!/usr/bin/env python3
"""Simple dual-side wheel speed tuner for Kenny's two KENNY_SIDE_V3 ESP32 boards.

Edit LEFT_PWM / RIGHT_PWM below, or pass them on the command line:
    python3 scripts/pi5_side_speed_control.py --left 160 --right 140 --seconds 2.0
    python3 scripts/pi5_side_speed_control.py --left -180 --right 180 --seconds 1.5

Note: Close the web-drive stack (Ctrl+C / stop kenny-wd-drive_bridge) before
running this script so it can open both ESP32 serial ports exclusively.
"""
import argparse
import time
import serial

# --- Adjustable defaults (edit these or use --left / --right / --seconds) ---
LEFT_PORT = "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1:1.0-port0"
RIGHT_PORT = "/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0"

LEFT_PWM = 150       # -190 to +190 (positive = forward, negative = reverse)
RIGHT_PWM = 150      # -190 to +190 (positive = forward, negative = reverse)
DURATION_SECONDS = 2.0
MAX_PWM = 190        # KENNY_SIDE_V3 firmware cap is 191
# ---------------------------------------------------------------------------


def open_board(port):
    link = serial.Serial(baudrate=115200, timeout=0.05, write_timeout=0.05, exclusive=True)
    link.port = port
    link.dtr = False
    link.rts = False
    link.open()
    link.reset_input_buffer()
    return link


def stop_board(link):
    for cmd in (b"P 0 0 0\n", b"DISARM\n", b"STOP\n"):
        try:
            link.write(cmd)
        except OSError:
            pass


def read_status(link):
    link.write(b"STATUS\n")
    deadline = time.monotonic() + 0.08
    while time.monotonic() < deadline:
        line = link.readline().decode("ascii", "replace").strip()
        parts = line.split()
        if len(parts) == 10 and parts[0] == "S":
            return f"armed={parts[2]} pwm={parts[8]}/{parts[9]} enc={parts[4]}/{parts[5]} err={parts[6]}/{parts[7]}"
    return "(no reply)"


def clamp_pwm(value):
    if not -MAX_PWM <= value <= MAX_PWM:
        raise ValueError(f"PWM must be between -{MAX_PWM} and +{MAX_PWM} (got {value})")
    return int(value)


def main():
    parser = argparse.ArgumentParser(description="Adjust left and right wheel speeds independently.")
    parser.add_argument("--left", type=int, default=LEFT_PWM, help=f"Left side PWM (-{MAX_PWM}..{MAX_PWM})")
    parser.add_argument("--right", type=int, default=RIGHT_PWM, help=f"Right side PWM (-{MAX_PWM}..{MAX_PWM})")
    parser.add_argument("--seconds", type=float, default=DURATION_SECONDS, help="Run duration in seconds (0.1..10.0)")
    parser.add_argument("--left-port", default=LEFT_PORT)
    parser.add_argument("--right-port", default=RIGHT_PORT)
    args = parser.parse_args()

    left_pwm = clamp_pwm(args.left)
    right_pwm = clamp_pwm(args.right)
    if not 0.1 <= args.seconds <= 10.0:
        parser.error("--seconds must be between 0.1 and 10.0")

    left = open_board(args.left_port)
    right = open_board(args.right_port)
    try:
        # Ensure both boards start disarmed, configure sides, and arm.
        stop_board(left)
        stop_board(right)
        time.sleep(0.05)
        left.write(b"SIDE L\n")
        right.write(b"SIDE R\n")
        time.sleep(0.05)
        left.reset_input_buffer()
        right.reset_input_buffer()

        left.write(b"ARM\n")
        right.write(b"ARM\n")

        print(f"Driving: LEFT={left_pwm} PWM, RIGHT={right_pwm} PWM for {args.seconds:.1f}s (Ctrl+C to stop)")
        seq = 0
        end = time.monotonic() + args.seconds
        last_print = 0.0
        while time.monotonic() < end:
            tick_start = time.monotonic()
            seq += 1
            left.write(f"P {seq} {left_pwm} {left_pwm}\n".encode())
            right.write(f"P {seq} {right_pwm} {right_pwm}\n".encode())
            ls = read_status(left)
            rs = read_status(right)
            if tick_start - last_print >= 0.25:
                print(f"  L: {ls or '(no reply)'}  |  R: {rs or '(no reply)'}")
                last_print = tick_start
            # 20 Hz keepalive (well inside 200 ms ESP32 hardware watchdog)
            time.sleep(max(0.0, tick_start + 0.05 - time.monotonic()))
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        stop_board(left)
        stop_board(right)
        left.close()
        right.close()
        print("Both boards stopped and disarmed.")


if __name__ == "__main__":
    main()
