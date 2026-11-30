#!/usr/bin/env python3
"""Auto-discover Kenny's hardware serial components (LiDAR, Left ESP32, Right ESP32).

1. Uses explicitly configured paths (KENNY_LIDAR_PATH, KENNY_LEFT_WHEEL_PATH,
   KENNY_RIGHT_WHEEL_PATH) or the verified default /dev/serial/by-path links
   whenever all three exist.
2. Fallback: if any default path is missing (e.g. USB hub replugged or
   re-enumerated after reboot), scans /dev/serial/by-path/* (skipping usbv2
   aliases and Arduino CH340/Uno ports), probes candidate ports with HELLO
   over stdlib termios to identify ESP32 wheel controllers, and assigns the
   remaining CP2102 port as the LiDAR.

Outputs KEY=VALUE lines suitable for `eval` in bash when all 3 are found.
Exits 0 on success, 1 if any required component is still missing.
"""
import os
from pathlib import Path
import select
import sys
import termios
import time

DEFAULT_LIDAR = "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:1.4:1.0-port0"
DEFAULT_LEFT = "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0"
DEFAULT_RIGHT = "/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0"

ARDUINO_VIDS = {"1a86", "2341", "2a03"}


def _usb_vid_for_tty(dev_path):
    try:
        tty_name = Path(dev_path).resolve().name
        sys_dev = Path("/sys/class/tty") / tty_name / "device"
        cur = sys_dev.resolve()
        for _ in range(6):
            vid_file = cur / "idVendor"
            if vid_file.is_file():
                return vid_file.read_text().strip().lower()
            cur = cur.parent
    except OSError:
        pass
    return ""


def _probe_esp32(dev_path, timeout=0.6):
    """Send HELLO to a serial port using stdlib termios; return ('esp32', reply) or ('other', '')."""
    fd = None
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        os.write(fd, b"HELLO\n")
        deadline = time.monotonic() + timeout
        buf = b""
        while time.monotonic() < deadline:
            r, _, _ = select.select([fd], [], [], 0.08)
            if not r:
                continue
            chunk = os.read(fd, 256)
            if not chunk:
                break
            buf += chunk
            text = buf.decode("ascii", errors="ignore")
            if "HELLO" in text or "KENNY" in text or "STATUS" in text or "SIDE" in text:
                return ("esp32", text.strip())
    except OSError:
        pass
    finally:
        if fd is not None:
            try:
                os.close(fd)
            except OSError:
                pass
    return ("other", "")


def discover():
    pref_lidar = os.environ.get("KENNY_LIDAR_PATH", DEFAULT_LIDAR)
    pref_left = os.environ.get("KENNY_LEFT_WHEEL_PATH", DEFAULT_LEFT)
    pref_right = os.environ.get("KENNY_RIGHT_WHEEL_PATH", DEFAULT_RIGHT)

    if all(Path(p).exists() for p in (pref_lidar, pref_left, pref_right)):
        return pref_lidar, pref_left, pref_right, []

    by_path = Path("/dev/serial/by-path")
    candidates = []
    seen_real = set()
    if by_path.is_dir():
        for entry in sorted(by_path.iterdir()):
            if "usbv2" in entry.name:
                continue
            try:
                real = str(entry.resolve())
            except OSError:
                continue
            if real in seen_real:
                continue
            seen_real.add(real)
            vid = _usb_vid_for_tty(real)
            if vid in ARDUINO_VIDS:
                continue
            candidates.append(str(entry))

    esp_ports = []
    lidar_ports = []
    for port in candidates:
        kind, reply = _probe_esp32(port)
        if kind == "esp32":
            esp_ports.append((port, reply))
        else:
            lidar_ports.append(port)

    lidar = pref_lidar if Path(pref_lidar).exists() else (lidar_ports[0] if lidar_ports else "")
    left = pref_left if Path(pref_left).exists() else ""
    right = pref_right if Path(pref_right).exists() else ""

    unused_esp = [p for p, _ in esp_ports if p not in (left, right, lidar)]
    if not left and unused_esp:
        left = unused_esp.pop(0)
    if not right and unused_esp:
        right = unused_esp.pop(0)
    if not lidar:
        rem = [p for p in candidates if p not in (left, right)]
        if rem:
            lidar = rem[0]

    missing = []
    if not lidar:
        missing.append("LiDAR")
    if not left:
        missing.append("Left ESP32")
    if not right:
        missing.append("Right ESP32")
    return lidar, left, right, missing


def main():
    lidar, left, right, missing = discover()
    if missing:
        print(f"Missing components: {', '.join(missing)}", file=sys.stderr)
        sys.exit(1)
    print(f"KENNY_LIDAR_PATH='{lidar}'")
    print(f"KENNY_LEFT_WHEEL_PATH='{left}'")
    print(f"KENNY_RIGHT_WHEEL_PATH='{right}'")


if __name__ == "__main__":
    main()
