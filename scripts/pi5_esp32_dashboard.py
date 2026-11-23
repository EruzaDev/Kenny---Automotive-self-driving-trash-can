#!/usr/bin/env python3
"""Native diagnostics and guarded bench controls for two Kenny ESP32 wheel controllers."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import os
from pathlib import Path
from queue import Empty, Queue
import socket
import stat
from tempfile import NamedTemporaryFile
from threading import Barrier, BrokenBarrierError, Event, Thread
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from typing import Callable, TypeVar

import serial


PORT_PREFIX = "/dev/serial/by-path/platform-xhci-hcd.0-usb-0:"
DEFAULT_PORTS = tuple(f"{PORT_PREFIX}{port}:1.0-port0" for port in ("2.1", "2.2"))
BAUD = 115200
KENNY_COUNTS_PER_REV = 1320
PROFILE_REFERENCE_RPM = 17.5
PROFILE_FEEDBACK_SCALE = 2.0  # The original bench profile used 660 counts/rev.
STALE_AFTER = 1.0
PWM_LIMIT = 191
RPM_LIMIT = 180
RAMP_START_RPM = 18
RAMP_THRESHOLD_RPM = 22
RAMP_RPM_PER_SECOND = 75
START_PWM_LIMIT = 75
HOLD_LIMIT_S = 4.0
HEARTBEAT_LIMIT_S = 0.18
START_SYNC_LEAD_S = 0.02
STAGGER_INTERVAL_S = 0.31
Reply = TypeVar("Reply")


class RequestCancelled(Exception):
    """An active request ended because the operator or another board stopped the run."""


@dataclass(frozen=True)
class WheelDefaults:
    ports: tuple[str, str]
    left_index: int | None
    mode: str
    counts_per_rev: int
    pwm_ceiling: int
    shared_rpm: int
    independent_rpm: bool
    start_together: bool
    swap_encoders: tuple[bool, bool]
    selected: tuple[bool, bool, bool, bool]
    pwm_targets: tuple[int, int, int, int]
    rpm_targets: tuple[int, int, int, int]

    @classmethod
    def from_json(cls, data, ports: tuple[str, str]) -> WheelDefaults:
        if not isinstance(data, dict) or data.get("version") != 1:
            raise ValueError("Unknown wheel defaults format")
        if data.get("ports") != list(ports):
            raise ValueError("Saved left/right assignment does not match the current USB paths")

        def valid_int(value, low, high):
            return type(value) is int and low <= value <= high

        def bounded(key, low, high):
            value = data.get(key)
            if not valid_int(value, low, high):
                raise ValueError(f"Invalid {key} in saved defaults")
            return value

        def sequence(key, length, valid):
            values = data.get(key)
            if not isinstance(values, list) or len(values) != length or not all(map(valid, values)):
                raise ValueError(f"Invalid {key} in saved defaults")
            return tuple(values)

        left = data.get("left_index")
        mode = data.get("mode")
        independent, together = data.get("independent_rpm"), data.get("start_together")
        if ((left is not None and not valid_int(left, 0, 1)) or mode not in ("PWM", "RPM")
                or type(independent) is not bool or type(together) is not bool):
            raise ValueError("Invalid board assignment or control mode in saved defaults")
        return cls(
            ports=ports, left_index=left, mode=mode,
            counts_per_rev=bounded("counts_per_rev", 1, 100000), pwm_ceiling=bounded("pwm_ceiling", 1, PWM_LIMIT),
            shared_rpm=bounded("shared_rpm", -RPM_LIMIT, RPM_LIMIT),
            independent_rpm=independent, start_together=together,
            swap_encoders=sequence("swap_encoders", 2, lambda v: type(v) is bool),
            selected=sequence("selected", 4, lambda v: type(v) is bool),
            pwm_targets=sequence("pwm_targets", 4, lambda v: valid_int(v, -PWM_LIMIT, PWM_LIMIT)),
            rpm_targets=sequence("rpm_targets", 4, lambda v: valid_int(v, -RPM_LIMIT, RPM_LIMIT)),
        )


def defaults_path() -> Path:
    base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "kenny" / "wheel-control.json"


def load_defaults(path: Path, ports: tuple[str, str] | None = None) -> WheelDefaults | None:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    if ports is None:
        saved_ports = data.get("ports") if isinstance(data, dict) else None
        if not isinstance(saved_ports, list) or len(saved_ports) != 2 or not all(isinstance(p, str) for p in saved_ports):
            raise ValueError("Saved USB paths must identify two controllers")
        validated = tuple(str(board_path(port)) for port in saved_ports)
        if validated[0] == validated[1]:
            raise ValueError("Saved USB paths must identify different controllers")
        ports = validated
    return WheelDefaults.from_json(data, ports)


def save_defaults(path: Path, defaults: WheelDefaults) -> None:
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    temp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
            temp = Path(file.name)
            json.dump({"version": 1, **asdict(defaults)}, file, indent=2)
            file.write("\n")
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


@dataclass(frozen=True)
class Status:
    uptime_ms: int
    armed: int
    sequence: int
    c0_ticks: int
    c1_ticks: int
    c0_errors: int
    c1_errors: int
    m1_pwm: int
    m2_pwm: int


def parse_status(line: str) -> Status | None:
    fields = line.split()
    if len(fields) != 10 or fields[0] != "S":
        return None
    try:
        result = Status(*(int(field) for field in fields[1:]))
    except ValueError:
        return None
    if result.armed not in (0, 1):
        return None
    return result


def request(link, command: bytes, parse: Callable[[str], Reply | None], stop: Event,
            timeout: float = 0.6) -> tuple[str, Reply]:
    if stop.is_set():
        raise RequestCancelled
    link.write(command)
    deadline = time.monotonic() + timeout
    while not stop.is_set() and time.monotonic() < deadline:
        raw = link.read_until(size=256)
        line = raw.decode("ascii", errors="replace").strip()
        reply = parse(line)
        if reply is not None:
            return line, reply
    if stop.is_set():
        raise RequestCancelled
    raise TimeoutError(f"No valid {command.decode().strip()} reply")


def firmware_info(link, stop: Event) -> str:
    return request(link, b"HELLO\n", lambda line: line if line.startswith("KENNY_SIDE_V3 115200 ") else None,
                   stop)[1]


def read_status(link, stop: Event, timeout: float = 0.6) -> tuple[str, Status]:
    return request(link, b"STATUS\n", parse_status, stop, timeout)


def rpm_between(old: Status, new: Status, counts_per_rev: int) -> tuple[float, float] | None:
    elapsed = (new.uptime_ms - old.uptime_ms) / 1000
    if not 0 < elapsed <= 1:
        return None
    scale = 60 / (elapsed * counts_per_rev)
    return (new.c0_ticks - old.c0_ticks) * scale, (new.c1_ticks - old.c1_ticks) * scale


@dataclass(frozen=True)
class SpeedProfile:
    pwm_at_reference_rpm: float
    breakaway_pwm: int


# The bench measurements apply only to Kenny's verified left/right USB assignment.
KENNY_SPEED_PROFILES = (
    (SpeedProfile(7, 72), SpeedProfile(8, 75)),
    (SpeedProfile(12, 74), SpeedProfile(6, 72)),
)


@dataclass(frozen=True)
class DrivePlan:
    side: str
    targets: tuple[int, int]
    swap_encoders: bool
    profiles: tuple[SpeedProfile | None, SpeedProfile | None] | None = None


class HoldRun:
    """A single, expiring run. Any selected board can cancel the whole group."""

    def __init__(self, plans: tuple[DrivePlan, DrivePlan], mode: str, cpr: int, limit: int,
                 start_together: bool = False):
        self.plans, self.mode, self.cpr, self.limit = plans, mode, cpr, limit
        self.start_together = start_together
        self.created = self.heartbeat = time.monotonic()
        self.stop = Event()
        self.start_at = 0.0
        self.ready = Barrier(sum(any(plan.targets) for plan in plans), action=self.schedule_start)

    def schedule_start(self) -> None:
        self.start_at = time.monotonic() + START_SYNC_LEAD_S

    def wheel_onsets(self, plan: DrivePlan) -> tuple[float, float]:
        if self.mode != "RPM" or self.start_together:
            return self.start_at, self.start_at
        # Interleave left/right starts to avoid loading the shared supply with
        # four stationary motors at once.
        slots = [(side.side, motor) for motor in range(2) for side in self.plans if side.targets[motor]]
        return tuple(self.start_at + STAGGER_INTERVAL_S * slots.index((plan.side, i)) if target else self.start_at
                     for i, target in enumerate(plan.targets))

    def alive(self) -> bool:
        now = time.monotonic()
        return (not self.stop.is_set() and now - self.created < HOLD_LIMIT_S
                and now - self.heartbeat < HEARTBEAT_LIMIT_S)

    def cancel(self) -> None:
        self.stop.set()
        self.ready.abort()


def matched_pwm(target: int, measured: float, integral: float, elapsed: float, cap: int,
                profile: SpeedProfile | None = None) -> tuple[int, float]:
    if target == 0:
        return 0, 0.0
    error = abs(target) - abs(measured)
    feedforward = (profile.pwm_at_reference_rpm * abs(target) / PROFILE_REFERENCE_RPM
                   if profile else 45 + 0.55 * abs(target))
    kp, ki = (0.55 * PROFILE_FEEDBACK_SCALE, 1.45 * PROFILE_FEEDBACK_SCALE) if profile else (0.75, 1.6)
    raw = feedforward + kp * error + integral
    if 0 < raw < cap or (raw >= cap and error < 0) or (raw <= 0 and error > 0):
        integral = max(-cap, min(cap, integral + ki * error * elapsed))
    pwm = round(max(0, min(cap, feedforward + kp * error + integral)))
    return (pwm if target > 0 else -pwm), integral


def breakaway_pwm(target: int, cap: int, profile: SpeedProfile) -> int:
    if target == 0:
        return 0
    return min(cap, profile.breakaway_pwm) * (1 if target > 0 else -1)


def rpm_ramp(target: int, pwm_cap: int, elapsed: float) -> tuple[int, int]:
    """Slew higher speed commands and their PWM ceiling from the low-speed envelope."""
    if abs(target) <= RAMP_THRESHOLD_RPM:
        return target, pwm_cap
    speed = min(abs(target), RAMP_START_RPM + RAMP_RPM_PER_SECOND * max(0.0, elapsed))
    fraction = (speed - RAMP_START_RPM) / (abs(target) - RAMP_START_RPM)
    initial_cap = min(pwm_cap, START_PWM_LIMIT)
    cap = initial_cap + int((pwm_cap - initial_cap) * fraction)
    return round(speed) * (1 if target > 0 else -1), cap


def rpm_trip_limit(target: float) -> float:
    return abs(target) + max(25, min(35, abs(target) * 0.75))


def initial_rpm_pwm(target: int, pwm_ceiling: int, profile: SpeedProfile | None) -> int:
    rpm, cap = rpm_ramp(target, pwm_ceiling, 0)
    return breakaway_pwm(rpm, cap, profile) if profile else matched_pwm(rpm, 0, 0, 0, cap)[0]


def encoder_fault(old: tuple[int, int], new: tuple[int, int], swap: bool) -> str:
    channels = [f"M{2 - i if swap else i + 1} (C{i}: {a} → {b})"
                for i, (a, b) in enumerate(zip(old, new)) if a != b]
    return "Encoder error: " + ", ".join(channels)


def drive_board(link, run: HoldRun, plan: DrivePlan, publish) -> None:
    """Run one side; do not send any nonzero PWM until all selected boards are ready."""
    try:
        link.timeout = 0.025
        link.write_timeout = 0.05
        link.write(b"STOP\n")
        _, stopped = read_status(link, run.stop, 0.12)
        if stopped.armed or stopped.m1_pwm or stopped.m2_pwm:
            raise ValueError("Could not confirm disarmed, zero-PWM status")
        def side_ack(line: str) -> str | None:
            token = line.removeprefix("#").strip().split()
            if token == ["OK"]:
                return line
            names = ("L", "LEFT") if plan.side == "L" else ("R", "RIGHT")
            return line if token[:2] == ["OK", "SIDE"] and len(token) >= 3 and token[2] in names else None

        request(link, f"SIDE {plan.side}\n".encode(), side_ack, run.stop, 0.14)
        if not run.alive():
            return
        link.write(b"ARM\n")
        raw, previous = read_status(link, run.stop, 0.08)
        if not previous.armed or previous.m1_pwm or previous.m2_pwm:
            raise ValueError("Could not confirm an armed board at zero PWM")
        run.ready.wait(timeout=0.55)
        unlock = run.wheel_onsets(plan)
        run.stop.wait(max(0.0, run.start_at - time.monotonic()))
        error_base = previous.c0_errors, previous.c1_errors
        applied = tuple(max(-run.limit, min(run.limit, target)) for target in plan.targets)
        profiles = plan.profiles or (None, None)
        if run.mode == "RPM":
            applied = tuple(initial_rpm_pwm(target, run.limit, profile)
                            for target, profile in zip(plan.targets, profiles))
        integrals = [0.0, 0.0]
        filtered = [0.0, 0.0]
        started = [False, False]
        last_motion = list(unlock)
        sequence = 1
        while run.alive():
            start = time.monotonic()
            # P replies, if any, are skipped while waiting for the next status frame.
            first, second = (pwm if start >= unlock[i] else 0 for i, pwm in enumerate(applied))
            link.write(f"P {sequence} {first} {second}\n".encode())
            sequence += 1
            raw, sample = read_status(link, run.stop, 0.08)
            publish(raw, sample)
            if not sample.armed or sample.sequence != sequence - 1 or sample.uptime_ms < previous.uptime_ms:
                raise ValueError("Board did not confirm the current drive command")
            if run.mode == "RPM":
                errors = sample.c0_errors, sample.c1_errors
                if errors != error_base:
                    raise ValueError(encoder_fault(error_base, errors, plan.swap_encoders))
                raw_rpm = rpm_between(previous, sample, run.cpr)
                if raw_rpm is None:
                    raise ValueError("Invalid encoder sampling interval")
                feedback = raw_rpm[::-1] if plan.swap_encoders else raw_rpm
                elapsed = (sample.uptime_ms - previous.uptime_ms) / 1000
                updated = []
                for i, (target, measurement) in enumerate(zip(plan.targets, feedback)):
                    profile = profiles[i]
                    scale = PROFILE_FEEDBACK_SCALE if profile else 1.0
                    if start < unlock[i]:
                        updated.append(initial_rpm_pwm(target, run.limit, profile))
                        continue
                    ramped, cap = rpm_ramp(target, run.limit, start - unlock[i])
                    filtered[i] = 0.65 * filtered[i] + 0.35 * abs(measurement)
                    if abs(measurement) >= min(4 / scale, abs(target) / 3):
                        last_motion[i] = start
                    if abs(measurement) >= min(10 / scale, abs(target) / 2):
                        started[i] = True
                    if target and start - last_motion[i] > 0.55:
                        raise ValueError(f"M{i + 1} has no encoder motion at reported PWM "
                                         f"{(sample.m1_pwm, sample.m2_pwm)[i]}")
                    trip = rpm_trip_limit(ramped * scale) / scale
                    if target and filtered[i] > trip:
                        raise ValueError(f"M{i + 1} overspeed: {filtered[i]:.1f} RPM; ramp target "
                                         f"{abs(ramped)} of {abs(target)} RPM, cutoff {trip:.1f} RPM")
                    if profile and not started[i]:
                        pwm = breakaway_pwm(target, cap, profile)
                    else:
                        pwm, integrals[i] = matched_pwm(ramped, filtered[i], integrals[i], elapsed, cap, profile)
                    updated.append(pwm)
                applied = tuple(updated)
            previous = sample
            run.stop.wait(max(0.0, 0.045 - (time.monotonic() - start)))
    finally:
        run.cancel()
        try:
            link.write(b"STOP\n")
        finally:
            link.timeout = 0.15
            link.write_timeout = 0.4


def board_path(port: str) -> Path:
    path = Path(port)
    if path.parent != Path("/dev/serial/by-path"):
        raise ValueError("Use a verified /dev/serial/by-path/ port, not ttyUSB or by-id.")
    if path.name.startswith("platform-xhci-hcd.") and path.name.endswith(
        ("-usb-0:2.3:1.0-port0", "-usbv2-0:2.3:1.0-port0")
    ):
        raise ValueError("Hub port 2.3 is reserved for the LiDAR on Kenny.")
    return path


def monitor(index: int, port: Path, other_port: Path, stop: Event, events: Queue, get_run=lambda: None,
            stop_request: Event | None = None) -> None:
    previous_error = None
    while not stop.is_set():
        try:
            target = port.resolve(strict=True)
            if target == other_port.resolve():
                raise ValueError("Both selections resolve to the same device")
            if (target.parent != Path("/dev") or not target.name.startswith(("ttyUSB", "ttyACM"))
                    or not stat.S_ISCHR(target.stat().st_mode)):
                raise ValueError("Not a USB serial character device")
            with serial.Serial(baudrate=BAUD, timeout=0.15, write_timeout=0.4, exclusive=True) as link:
                link.dtr = link.rts = False
                link.port = str(target)
                link.open()
                if stop.wait(0.5):
                    return
                link.reset_input_buffer()
                banner = firmware_info(link, stop)
                if "WATCHDOG_200MS" not in banner:
                    raise ValueError("Firmware did not advertise the 200 ms watchdog")
                events.put((index, "connection", f"{target.name} · {banner}"))
                previous_error = None
                while not stop.is_set():
                    if stop_request is not None and stop_request.is_set():
                        link.write(b"STOP\n")
                        stop_request.clear()
                        events.put((index, "event", "Software STOP sent"))
                    run = get_run()
                    if run and run.alive() and any(run.plans[index].targets):
                        events.put((index, "event", f"Starting guarded {run.mode} command"))
                        try:
                            drive_board(link, run, run.plans[index],
                                        lambda raw, state: events.put(
                                            (index, "status", (time.monotonic(), raw, state))))
                        except RequestCancelled:
                            pass
                        except BrokenBarrierError:
                            events.put((index, "event", "Motion ended: selected controllers did not start together"))
                        except (OSError, ValueError) as exc:
                            events.put((index, "event", f"Motion ended: {exc}"))
                        finally:
                            events.put((index, "event", "Motion ended; STOP requested"))
                    raw, status = read_status(link, stop)
                    events.put((index, "status", (time.monotonic(), raw, status)))
                    stop.wait(0.05)
        except RequestCancelled:
            return
        except (OSError, ValueError) as exc:
            detail = str(exc)
            if not stop.is_set() and detail != previous_error:
                events.put((index, "error", detail))
                previous_error = detail
            stop.wait(1.5)


class Dashboard:
    def __init__(self, root: tk.Tk, ports: tuple[Path, Path], defaults: WheelDefaults | None = None,
                 odom_socket: Path | None = None):
        self.root, self.ports = root, ports
        self.odom_socket = os.fspath(odom_socket) if odom_socket else None
        self.odom_sender = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) if odom_socket else None
        if self.odom_sender:
            self.odom_sender.setblocking(False)
        self.usb_names = tuple(f"USB {path.name.split(':')[1]}" if path.name.count(":") >= 2 else path.name
                               for path in ports)
        self.stop = Event()
        self.stop_requests = (Event(), Event())
        self.events: Queue = Queue()
        self.latest = [None, None]
        self.connection = ["Waiting for board…", "Waiting for board…"]
        self.rpm: list[tuple[float, float] | None] = [None, None]
        self.run: HoldRun | None = None
        self.holding = False
        self.log_lines: list[str] = []
        self.health = []
        self.encoder = []
        self.raw = []
        self.detail = []
        self.workers: list[Thread] = []

        root.title("Kenny · Wheel Control")
        root.geometry("1060x660")
        root.minsize(820, 610)
        root.configure(background="#101923")
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure(".", background="#101923", foreground="#d7e3ed")
        style.configure("Card.TLabelframe", background="#182633", bordercolor="#324657")
        style.configure("Card.TLabelframe.Label", foreground="#79d7ff", font=("TkDefaultFont", 12, "bold"))
        style.configure("Card.TLabel", background="#182633")
        style.configure("Card.TCheckbutton", background="#182633")
        style.map("Card.TCheckbutton", background=[("active", "#233746")])
        style.configure("Muted.TLabel", foreground="#a9becf")
        style.configure("Step.TLabel", foreground="#e5f1fa", font=("TkDefaultFont", 12, "bold"))
        style.configure("TButton", background="#264052", padding=(10, 5), relief="flat")
        style.map("TButton", background=[("active", "#345a70")])
        style.configure("Drive.TButton", background="#16788c", foreground="white",
                        font=("TkDefaultFont", 11, "bold"), padding=(14, 10))
        style.map("Drive.TButton", background=[("disabled", "#243441"), ("active", "#146575")],
                  foreground=[("disabled", "#9aafbf")])
        style.configure("Stop.TButton", background="#b82f3b", foreground="white",
                        font=("TkDefaultFont", 11, "bold"), padding=(14, 9))
        style.map("Stop.TButton", background=[("active", "#962835")])
        style.configure("TNotebook", borderwidth=0, background="#101923", tabmargins=(0, 0, 0, 0))
        style.configure("TNotebook.Tab", padding=(15, 7), background="#21313e")
        style.map("TNotebook.Tab", background=[("selected", "#2b4b60")], foreground=[("selected", "white")])
        style.configure("TEntry", fieldbackground="#233746", insertcolor="white")
        style.map("TEntry", fieldbackground=[("disabled", "#1c2a33")], foreground=[("disabled", "#9aafbf")])
        style.configure("TSpinbox", fieldbackground="#233746", insertcolor="white", arrowcolor="#d7e3ed")
        style.map("TSpinbox", fieldbackground=[("disabled", "#1c2a33")], foreground=[("disabled", "#9aafbf")])
        style.configure("TCombobox", fieldbackground="#233746", arrowcolor="#d7e3ed")
        style.map("TCombobox", fieldbackground=[("readonly", "#233746")], foreground=[("readonly", "#d7e3ed")])

        main = ttk.Frame(root, padding=16)
        main.pack(fill="both", expand=True)
        header = ttk.Frame(main)
        header.pack(fill="x", pady=(0, 12))
        title = ttk.Frame(header)
        title.pack(side="left")
        ttk.Label(title, text="Kenny Wheel Control", font=("TkDefaultFont", 20, "bold")).pack(anchor="w")
        self.overview = tk.Label(title, text="Connecting to wheel controllers…", background="#101923",
                                 foreground="#a9becf", anchor="w")
        self.overview.pack(anchor="w")
        ttk.Button(header, text="STOP   Esc", command=self.cancel_from_ui, style="Stop.TButton").pack(side="right")
        ttk.Button(header, text="Save as default", command=self.save_current_defaults).pack(side="right", padx=(0, 10))
        self.tabs = ttk.Notebook(main)
        self.tabs.pack(fill="both", expand=True)
        drive = ttk.Frame(self.tabs, padding=(3, 10))
        details = ttk.Frame(self.tabs, padding=(3, 10))
        self.tabs.add(drive, text="Drive")
        self.tabs.add(details, text="Diagnostics & calibration")
        self.build_controls(drive, details)
        if defaults is not None:
            self.apply_defaults(defaults)

        cards = ttk.Frame(details)
        cards.pack(fill="x")
        for i, usb in enumerate(self.usb_names):
            panel = ttk.LabelFrame(cards, text=f"{usb} · board {i + 1}", padding=12,
                                   style="Card.TLabelframe")
            panel.grid(row=0, column=i, sticky="nsew", padx=(0, 8) if i == 0 else (8, 0))
            cards.columnconfigure(i, weight=1, uniform="board")
            self.health.append(tk.Label(panel, text="Connecting…", background="#182633", foreground="#f4bf69",
                                        font=("TkDefaultFont", 12, "bold"), anchor="w"))
            self.health[i].pack(fill="x")
            self.detail.append(ttk.Label(panel, text="Waiting for firmware reply", style="Card.TLabel",
                                         wraplength=320))
            self.detail[i].pack(anchor="w", pady=(4, 8))
            self.encoder.append(ttk.Label(panel, text="Encoder C0: —\nEncoder C1: —\nPWM M1 / M2: —",
                                           style="Card.TLabel", font="TkFixedFont"))
            self.encoder[i].pack(anchor="w")
            self.raw.append(ttk.Label(panel, text="No status frame", style="Card.TLabel",
                                       font="TkFixedFont", wraplength=320))
            self.raw[i].pack(anchor="w", pady=(8, 0))

        log_header = ttk.Frame(details)
        log_header.pack(fill="x", pady=(10, 4))
        ttk.Label(log_header, text="Connection log", style="Step.TLabel").pack(side="left")
        ttk.Button(log_header, text="Export diagnostic JSON…", command=self.export).pack(side="right")
        log_frame = ttk.Frame(details)
        log_frame.pack(fill="both", expand=True)
        self.log = tk.Text(log_frame, height=6, wrap="word", state="disabled", background="#0b141d",
                           foreground="#d7e3ed", font="TkFixedFont", highlightthickness=0)
        bar = ttk.Scrollbar(log_frame, command=self.log.yview)
        self.log.configure(yscrollcommand=bar.set)
        self.log.pack(side="left", fill="both", expand=True)
        bar.pack(side="right", fill="y")
        for index, port in enumerate(ports):
            worker = Thread(target=monitor,
                            args=(index, port, ports[1 - index], self.stop, self.events, lambda: self.run,
                                  self.stop_requests[index]),
                            daemon=True)
            worker.start()
            self.workers.append(worker)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<FocusOut>", lambda _event: self.root.after_idle(self.check_focus))
        self.root.bind("<Escape>", lambda _event: self.cancel_from_ui())
        self.tabs.bind("<<NotebookTabChanged>>", lambda _event: self.stop_motion("Stop requested · tab changed"))
        self.render_drive()
        self.root.after(100, self.update)

    def build_controls(self, main, details) -> None:
        self.left_board = tk.StringVar(value="Choose USB port…")
        self.confirm = tk.BooleanVar()
        self.mode = tk.StringVar(value="PWM")
        self.start_together = tk.BooleanVar()
        self.cpr = tk.StringVar(value=str(KENNY_COUNTS_PER_REV))
        self.cap = tk.StringVar(value="75")
        self.drive_message = tk.StringVar()
        self.next_step = tk.StringVar(value="Choose the USB port wired to the left wheels.")
        self.swaps = [tk.BooleanVar(value=False), tk.BooleanVar(value=True)]
        self.independent_rpm = tk.BooleanVar()
        self.shared_rpm = tk.StringVar(value=str(round(PROFILE_REFERENCE_RPM)))
        self.selected = [tk.BooleanVar() for _ in range(4)]
        self.targets = [tk.StringVar(value="35") for _ in range(4)]
        self.rpm_targets = [tk.StringVar(value=str(round(PROFILE_REFERENCE_RPM))) for _ in range(4)]
        self.role_panels, self.wheel_fields, self.wheel_readings = [], [], []
        self.motion_buttons = []

        identity = ttk.Frame(main)
        identity.pack(fill="x", pady=(0, 10))
        ttk.Label(identity, text="1  Assign the left controller", style="Step.TLabel").pack(side="left")
        self.left = ttk.Combobox(identity, textvariable=self.left_board, values=self.usb_names,
                                 state="readonly", width=21)
        self.left.pack(side="left", padx=10)
        self.left.bind("<<ComboboxSelected>>", self.assignment_changed)
        ttk.Label(identity, text="The other port becomes right. Trace the cables to confirm.",
                  style="Muted.TLabel").pack(side="left")

        selection = ttk.Frame(main)
        selection.pack(fill="x", pady=(0, 5))
        ttk.Label(selection, text="2  Select wheels and set speed", style="Step.TLabel").pack(side="left")
        for label, indices in (("All wheels", (0, 1, 2, 3)), ("Left only", (0, 1)),
                               ("Right only", (2, 3)), ("Clear", ())):
            ttk.Button(selection, text=label, command=lambda chosen=indices: self.select_wheels(chosen)).pack(
                side="left", padx=(6, 0))
        settings = ttk.Frame(main)
        settings.pack(fill="x", pady=(0, 6))
        ttk.Radiobutton(settings, text="Manual PWM", variable=self.mode, value="PWM",
                        command=self.change_mode).pack(side="left")
        ttk.Radiobutton(settings, text="Match wheel RPM", variable=self.mode, value="RPM",
                        command=self.change_mode).pack(side="left", padx=(12, 20))
        ttk.Label(settings, text="PWM ceiling").pack(side="left")
        ttk.Entry(settings, textvariable=self.cap, width=5).pack(side="left", padx=(6, 0))
        self.speed_note = ttk.Label(settings, style="Muted.TLabel")
        self.speed_note.pack(side="left", padx=12)
        self.rpm_options = ttk.Frame(main)
        ttk.Label(self.rpm_options, text="Shared target (RPM)").pack(side="left")
        self.shared_field = ttk.Spinbox(self.rpm_options, from_=-RPM_LIMIT, to=RPM_LIMIT, increment=5,
                                       textvariable=self.shared_rpm, width=6)
        self.shared_field.pack(side="left", padx=(6, 12))
        ttk.Checkbutton(self.rpm_options, text="Set different targets per wheel", variable=self.independent_rpm,
                        command=self.change_mode).pack(side="left")

        self.wheels = ttk.Frame(main)
        self.wheels.pack(fill="x", pady=(0, 10))
        self.target_headings = []
        for side in ("Left", "Right"):
            i = len(self.role_panels)
            card = ttk.LabelFrame(self.wheels, text=f"{side} side · USB not assigned", padding=10,
                                  style="Card.TLabelframe")
            card.grid(row=0, column=i, sticky="nsew", padx=(0, 4) if i == 0 else (4, 0))
            self.wheels.columnconfigure(i, weight=1, uniform="side")
            self.role_panels.append(card)
            card.columnconfigure(2, weight=1)
            title = ttk.Label(card, text="Target PWM", style="Card.TLabel")
            title.grid(row=0, column=1, sticky="w", padx=8)
            self.target_headings.append(title)
            ttk.Label(card, text="Live RPM  /  PWM", style="Card.TLabel").grid(row=0, column=2, sticky="w")
            for motor in range(2):
                j, row = 2 * i + motor, motor + 1
                ttk.Checkbutton(card, text=f"Motor {row}", variable=self.selected[j],
                                style="Card.TCheckbutton").grid(row=row, column=0, sticky="w", pady=(5, 0))
                self.wheel_fields.append(ttk.Entry(card, textvariable=self.targets[j], width=7))
                self.wheel_fields[j].grid(row=row, column=1, sticky="w", padx=8, pady=(5, 0))
                self.wheel_readings.append(ttk.Label(card, text="—   /   —", style="Card.TLabel", font="TkFixedFont"))
                self.wheel_readings[j].grid(row=row, column=2, sticky="w", pady=(5, 0))

        controls = ttk.Frame(main)
        controls.pack(fill="x")
        ttk.Label(controls, text="3  Hold to drive", style="Step.TLabel").pack(anchor="w")
        ttk.Checkbutton(controls, variable=self.confirm,
                        text="Wheels off the ground; wiring verified; motor-power cutoff within reach").pack(
                            anchor="w", pady=(3, 5))
        self.start_option = ttk.Frame(controls)
        ttk.Checkbutton(self.start_option, text="Start all selected wheels together", variable=self.start_together,
                        command=self.change_start_mode).pack(side="left")
        ttk.Label(self.start_option, text="Staggering reduces startup current spikes.", style="Muted.TLabel").pack(
            side="left", padx=(8, 0))
        row = ttk.Frame(controls)
        row.pack(fill="x")
        self.drive_buttons_row = row
        for label, direction in (("Hold forward", 1), ("Hold reverse", -1), ("Hold signed targets", 0)):
            button = ttk.Button(row, text=label, takefocus=False, width=17,
                                style="Drive.TButton" if direction else "TButton")
            self.motion_buttons.append(button)
            button.pack(side="left", padx=(0, 6))
            button.bind("<ButtonPress-1>", lambda _event, d=direction: self.start_motion(d))
            for event in ("<ButtonRelease-1>", "<Leave>"):
                button.bind(event, lambda _event: self.stop_motion("Released · stop requested"))
        self.countdown = ttk.Progressbar(row, maximum=HOLD_LIMIT_S, length=120)
        self.countdown.pack(side="right", padx=(8, 0))
        ttk.Label(controls, textvariable=self.next_step, style="Muted.TLabel").pack(anchor="w", pady=(6, 1))
        ttk.Label(controls, textvariable=self.drive_message).pack(anchor="w")

        calibration = ttk.LabelFrame(details, text="Encoder calibration", padding=8)
        calibration.pack(fill="x", pady=(0, 8))
        ttk.Label(calibration, text="Counts per wheel revolution").pack(side="left")
        ttk.Entry(calibration, textvariable=self.cpr, width=7).pack(side="left", padx=(6, 10))
        for side, swap in zip(("left", "right"), self.swaps):
            ttk.Checkbutton(calibration, text=f"Swap {side} encoder channels", variable=swap).pack(
                side="left", padx=(4, 8))
        ttk.Label(calibration, text="Lift wheels and turn each by hand to verify.", style="Muted.TLabel").pack(
            side="left", padx=(5, 0))
        self.change_mode()

    def select_wheels(self, selected) -> None:
        self.stop_motion("Stop requested · wheel selection changed")
        for i, value in enumerate(self.selected):
            value.set(i in selected)

    def assignment_changed(self, _event=None) -> None:
        self.stop_motion("Stop requested · board assignment changed")
        self.confirm.set(False)
        self.drive_message.set("")

    def change_mode(self) -> None:
        self.stop_motion("Stop requested · control mode changed")
        rpm = self.mode.get() == "RPM"
        independent = rpm and self.independent_rpm.get()
        if rpm:
            self.rpm_options.pack(fill="x", before=self.wheels, pady=(0, 6))
            self.start_option.pack(fill="x", before=self.drive_buttons_row, pady=(0, 5))
        else:
            self.rpm_options.pack_forget()
            self.start_option.pack_forget()
        self.shared_field.state(["disabled"] if independent else ["!disabled"])
        self.speed_note.configure(text=f"Up to {RPM_LIMIT} RPM; the PWM ceiling can limit speed." if rpm
                                  else "PWM is duty, not wheel speed.")
        for i, field in enumerate(self.wheel_fields):
            value = self.targets[i] if not rpm else self.rpm_targets[i] if independent else self.shared_rpm
            field.configure(textvariable=value, state="disabled" if rpm and not independent else "normal")
        for heading in self.target_headings:
            heading.configure(text="Target RPM" if rpm else "Target PWM")
        if rpm and not independent:
            self.motion_buttons[-1].pack_forget()
        elif not self.motion_buttons[-1].winfo_manager():
            self.motion_buttons[-1].pack(side="left", padx=(0, 6))

    def change_start_mode(self) -> None:
        self.stop_motion("Stop requested · start timing changed")
        self.confirm.set(False)

    def left_index(self) -> int | None:
        choice = self.left_board.get()
        return self.usb_names.index(choice) if choice in self.usb_names else None

    @staticmethod
    def integer(value: str, label: str, low: int, high: int) -> int:
        try:
            number = int(value)
        except ValueError:
            number = low - 1
        if not low <= number <= high:
            raise ValueError(f"Enter {label} from {low} to {high}.")
        return number

    def drive_setup(self, direction: int):
        left = self.left_index()
        if left is None:
            raise ValueError("Choose the USB port wired to the left wheels.")
        if not any(selected.get() for selected in self.selected):
            raise ValueError("Select at least one wheel, or choose All wheels.")
        mode = self.mode.get()
        rpm = mode == "RPM"
        cap = self.integer(self.cap.get(), "a PWM ceiling", 1, PWM_LIMIT)
        cpr = (self.integer(self.cpr.get(), "counts per revolution in Diagnostics", 1, 100000)
               if rpm else KENNY_COUNTS_PER_REV)
        limit = RPM_LIMIT if rpm else PWM_LIMIT
        source = (self.rpm_targets if self.independent_rpm.get() else [self.shared_rpm] * 4) if rpm else self.targets
        targets = []
        for selected, entry in zip(self.selected, source):
            target = self.integer(entry.get(), f"a {mode} target", -limit, limit) if selected.get() else 0
            targets.append(abs(target) * direction if direction else target)
        if not any(targets):
            raise ValueError("Set a nonzero target for at least one selected wheel.")
        calibrated = (rpm and tuple(map(str, self.ports)) == DEFAULT_PORTS and left == 0
                      and not self.swaps[0].get() and self.swaps[1].get() and cpr == KENNY_COUNTS_PER_REV)
        plans = []
        for i, side in enumerate(("L", "R")):
            pair = tuple(targets[2 * i:2 * i + 2])
            profiles = (tuple(profile if target >= 8 else None
                              for target, profile in zip(pair, KENNY_SPEED_PROFILES[i])) if calibrated else None)
            plans.append(DrivePlan(side, pair, self.swaps[i].get(), profiles))
        plans = tuple(plans)
        if left == 1:
            plans = plans[::-1]
        for i, (sample, plan) in enumerate(zip(self.latest, plans)):
            if any(plan.targets):
                if not sample or time.monotonic() - sample[0] >= 0.35:
                    raise ValueError(f"{self.usb_names[i]} has no fresh status. Check its USB cable.")
                if sample[2].armed or sample[2].m1_pwm or sample[2].m2_pwm:
                    raise ValueError(f"{self.usb_names[i]} is not disarmed at zero PWM.")
        if not self.confirm.get():
            raise ValueError("Confirm the wheels are raised and the physical cutoff is ready.")
        return plans, mode, cpr, cap

    def start_motion(self, direction: int) -> None:
        if self.run is not None:
            return
        try:
            setup = self.drive_setup(direction)
        except ValueError as exc:
            self.next_step.set(str(exc))
            return
        self.holding = True
        self.run = HoldRun(*setup, start_together=self.start_together.get())
        self.drive_message.set("")

    def stop_motion(self, message: str = "Stop requested") -> None:
        if self.run is not None:
            self.run.cancel()
            self.run = None
            self.drive_message.set(message)
        elif self.holding:
            self.drive_message.set(message)
        self.holding = False

    def cancel_from_ui(self) -> None:
        self.stop_motion()
        self.confirm.set(False)
        for request in self.stop_requests:
            request.set()
        self.drive_message.set("Software stop requested. Confirm the bench setup again to resume.")

    def check_focus(self) -> None:
        if self.run is not None and self.root.focus_get() is None:
            self.stop_motion("Stop requested · dashboard lost focus")

    def render_drive(self) -> None:
        now = time.monotonic()
        live = [sample[2] if sample and now - sample[0] < STALE_AFTER else None for sample in self.latest]
        connected = sum(state is not None for state in live)
        armed = any(state and state.armed for state in live)
        if armed:
            status, color = "Board reports armed", "#ff9aa3"
        elif connected == 2:
            status, color = "Both controllers online and disarmed", "#69ddb2"
        elif connected == 1:
            status, color = "One controller online · check the other USB cable", "#f4bf69"
        else:
            status, color = "Waiting for both controllers · check USB if this persists", "#f4bf69"
        self.overview.configure(text=status, foreground=color)

        left = self.left_index()
        for i, side in enumerate(("Left", "Right")):
            board = (left + i) % 2 if left is not None else None
            sample, rpm = (live[board], self.rpm[board]) if board is not None else (None, None)
            identity = "USB not assigned" if board is None else self.usb_names[board]
            if board is not None:
                identity += " · online" if sample else " · no data"
            self.role_panels[i].configure(text=f"{side} side · {identity}")
            if rpm is not None and self.swaps[i].get():
                rpm = rpm[::-1]
            for motor in range(2):
                speed = f"{abs(rpm[motor]):5.1f}" if sample and rpm is not None else "    —"
                pwm = f"{(sample.m1_pwm, sample.m2_pwm)[motor]:+4d}" if sample else "   —"
                self.wheel_readings[2 * i + motor].configure(text=f"{speed} / {pwm}")

        if self.run is not None:
            remaining = max(0.0, HOLD_LIMIT_S - (now - self.run.created))
            self.next_step.set(f"{self.run.mode} requested · {remaining:.1f}s left · release to stop.")
            self.countdown.configure(value=remaining)
            return
        self.countdown.configure(value=0)
        try:
            self.drive_setup(0)
        except ValueError as exc:
            self.next_step.set(str(exc))
            for button in self.motion_buttons:
                button.state(["disabled"])
        else:
            self.next_step.set("Ready for a bench test. Hold a direction; release to stop.")
            for button in self.motion_buttons:
                button.state(["!disabled"])

    def note(self, index: int, text: str) -> None:
        line = f"{datetime.now():%H:%M:%S}  ESP32 {index + 1}  {text}"
        self.log_lines = (self.log_lines + [line])[-100:]
        self.log.configure(state="normal")
        self.log.insert("end", line + "\n")
        if int(self.log.index("end-1c").split(".")[0]) > 101:
            self.log.delete("1.0", "2.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def current_defaults(self) -> WheelDefaults:
        return WheelDefaults(
            ports=tuple(map(str, self.ports)), left_index=self.left_index(), mode=self.mode.get(),
            counts_per_rev=self.integer(self.cpr.get(), "counts per revolution", 1, 100000),
            pwm_ceiling=self.integer(self.cap.get(), "a PWM ceiling", 1, PWM_LIMIT),
            shared_rpm=self.integer(self.shared_rpm.get(), "a shared RPM", -RPM_LIMIT, RPM_LIMIT),
            independent_rpm=self.independent_rpm.get(), start_together=self.start_together.get(),
            swap_encoders=tuple(var.get() for var in self.swaps), selected=tuple(var.get() for var in self.selected),
            pwm_targets=tuple(self.integer(var.get(), f"wheel {i + 1} PWM", -PWM_LIMIT, PWM_LIMIT)
                              for i, var in enumerate(self.targets)),
            rpm_targets=tuple(self.integer(var.get(), f"wheel {i + 1} RPM", -RPM_LIMIT, RPM_LIMIT)
                              for i, var in enumerate(self.rpm_targets)),
        )

    def apply_defaults(self, defaults: WheelDefaults) -> None:
        if defaults.left_index is not None:
            self.left_board.set(self.usb_names[defaults.left_index])
        self.mode.set(defaults.mode)
        self.cpr.set(str(defaults.counts_per_rev))
        self.cap.set(str(defaults.pwm_ceiling))
        self.shared_rpm.set(str(defaults.shared_rpm))
        self.independent_rpm.set(defaults.independent_rpm)
        self.start_together.set(defaults.start_together)
        for variables, values in ((self.swaps, defaults.swap_encoders), (self.selected, defaults.selected),
                                  (self.targets, defaults.pwm_targets), (self.rpm_targets, defaults.rpm_targets)):
            for var, value in zip(variables, values):
                var.set(value)
        self.confirm.set(False)
        self.change_mode()

    def save_current_defaults(self) -> None:
        if self.run is not None:
            self.drive_message.set("Release the drive button before saving defaults.")
            return
        try:
            save_defaults(defaults_path(), self.current_defaults())
        except (OSError, ValueError) as exc:
            self.drive_message.set(f"Defaults not saved: {exc}")
        else:
            self.drive_message.set("Saved as default. Bench confirmation is not saved.")

    def update(self) -> None:
        if self.run is not None:
            if not self.holding or not self.run.alive():
                self.stop_motion("Stop requested · hold expired or a controller cancelled. See Diagnostics for details.")
            else:
                self.run.heartbeat = time.monotonic()
        while True:
            try:
                i, kind, value = self.events.get_nowait()
            except Empty:
                break
            if kind == "status":
                previous = self.latest[i]
                if previous:
                    old, new = previous[2], value[2]
                    try:
                        cpr = self.run.cpr if self.run else int(self.cpr.get())
                        self.rpm[i] = rpm_between(old, new, cpr) if 1 <= cpr <= 100000 else None
                    except ValueError:
                        self.rpm[i] = None
                    if old.armed != new.armed:
                        self.note(i, "Firmware reports ARMED" if new.armed else "Firmware reports DISARMED")
                    if new.uptime_ms < old.uptime_ms:
                        self.note(i, "Board uptime went backwards (reset or counter wrap)")
                self.latest[i] = value
            elif kind == "event":
                self.note(i, value)
            else:
                self.connection[i] = value
                self.note(i, value)
                if kind == "error":
                    self.latest[i] = None
                    self.rpm[i] = None
                    if self.run and any(self.run.plans[i].targets):
                        self.stop_motion("Stop requested · selected controller disconnected.")

        if self.odom_sender and all(self.latest):
            payload = [[str(port), sample[0], sample[1]] for port, sample in zip(self.ports, self.latest)]
            try:
                self.odom_sender.sendto(json.dumps(payload).encode(), self.odom_socket)
            except OSError:
                # A missing or busy subscriber must not delay control or STOP.
                pass

        for i, sample in enumerate(self.latest):
            self.detail[i].configure(text=self.connection[i])
            if sample and time.monotonic() - sample[0] < STALE_AFTER:
                _, raw, state = sample
                self.health[i].configure(text="ARMED" if state.armed else "LIVE · DISARMED",
                                         foreground="#ff867b" if state.armed else "#62dcad")
                self.encoder[i].configure(text=(
                    f"Encoder C0: {state.c0_ticks:+d}   errors: {state.c0_errors}\n"
                    f"Encoder C1: {state.c1_ticks:+d}   errors: {state.c1_errors}\n"
                    + (f"RPM C0 / C1: {self.rpm[i][0]:+.1f} / {self.rpm[i][1]:+.1f}\n"
                       if self.rpm[i] is not None else "RPM C0 / C1: —\n") +
                    f"PWM M1 / M2: {state.m1_pwm:+d} / {state.m2_pwm:+d}\n"
                    f"Uptime: {state.uptime_ms / 1000:.1f}s   Seq: {state.sequence}"))
                self.raw[i].configure(text=raw)
            else:
                self.health[i].configure(text="STALE · RETRYING" if sample else "WAITING FOR STATUS",
                                         foreground="#f4bf69")
                self.encoder[i].configure(text="Encoder C0: —\nEncoder C1: —\nPWM M1 / M2: —")
                self.raw[i].configure(text="No fresh status frame")
        self.render_drive()
        self.root.after(100, self.update)

    def export(self) -> None:
        path = filedialog.asksaveasfilename(parent=self.root, defaultextension=".json",
                                            initialfile="kenny-esp32-diagnostics.json",
                                            filetypes=[("JSON", "*.json")])
        if not path:
            return
        now = time.monotonic()
        data = {"captured_at": datetime.now().astimezone().isoformat(),
                "counts_per_wheel_revolution": self.cpr.get(), "log": self.log_lines, "boards": []}
        for i, sample in enumerate(self.latest):
            data["boards"].append({
                "port": str(self.ports[i]), "connection": self.connection[i],
                "fresh": bool(sample and now - sample[0] < STALE_AFTER),
                "raw": sample[1] if sample else None, "status": asdict(sample[2]) if sample else None,
                "raw_encoder_rpm": self.rpm[i],
            })
        try:
            Path(path).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Could not save diagnostics", str(exc), parent=self.root)

    def close(self) -> None:
        self.stop_motion()
        self.stop.set()
        for worker in self.workers:
            worker.join(timeout=0.22)
        if self.odom_sender:
            self.odom_sender.close()
        self.root.destroy()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ports", nargs=2, metavar=("BOARD1", "BOARD2"),
                        help="override the saved /dev/serial/by-path/ links for the two ESP32s")
    parser.add_argument("--odom-socket", type=Path, help="mirror encoder status to a local ROS listener")
    args = parser.parse_args()
    defaults_error = None
    explicit = tuple(args.ports) if args.ports else None
    try:
        defaults = load_defaults(defaults_path(), explicit)
    except (OSError, ValueError) as exc:
        defaults, defaults_error = None, str(exc)
    ports = explicit or (defaults.ports if defaults is not None else DEFAULT_PORTS)
    try:
        first, second = (board_path(port) for port in ports)
        if first == second or first.resolve() == second.resolve():
            raise ValueError("Specify two different USB serial ports.")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    root = tk.Tk()
    app = Dashboard(root, (first, second), defaults, args.odom_socket)
    if defaults_error is not None:
        app.drive_message.set(f"Defaults not loaded: {defaults_error}")
    root.mainloop()


if __name__ == "__main__":
    main()
