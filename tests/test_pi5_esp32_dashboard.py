import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier, Event
import time
import tkinter as tk
from unittest.mock import Mock, call, patch

from scripts.pi5_esp32_dashboard import (
    DEFAULT_PORTS, KENNY_COUNTS_PER_REV, KENNY_SPEED_PROFILES, Dashboard, DrivePlan, HoldRun, Status,
    WheelDefaults, board_path, breakaway_pwm, drive_board, encoder_fault, firmware_info, initial_rpm_pwm,
    load_defaults, matched_pwm,
    parse_status, read_status, rpm_between, rpm_ramp, rpm_trip_limit, save_defaults,
)


class DashboardProtocolTests(unittest.TestCase):
    def test_saved_defaults_round_trip_and_reject_changed_ports(self):
        defaults = WheelDefaults(
            DEFAULT_PORTS, 0, "RPM", 1320, 180, 75, True, True, (False, True),
            (True,) * 4, (35,) * 4, (50, 60, 180, 180),
        )
        with TemporaryDirectory() as directory:
            path = Path(directory) / "kenny" / "wheel-control.json"
            self.assertIsNone(load_defaults(path, DEFAULT_PORTS))
            save_defaults(path, defaults)
            self.assertEqual(load_defaults(path, DEFAULT_PORTS), defaults)
            self.assertEqual(load_defaults(path), defaults)
            with self.assertRaisesRegex(ValueError, "USB paths"):
                load_defaults(path, DEFAULT_PORTS[::-1])
            self.assertNotIn("confirm", path.read_text())

    def test_signed_raw_encoder_counts_and_pwm(self):
        self.assertEqual(parse_status("S 324 0 7 -300 208 2 4 -24 18"), Status(324, 0, 7, -300, 208, 2, 4, -24, 18))

    def test_rejects_non_status_and_bad_fields(self):
        for line in ("", "KENNY_SIDE_V3 READY_DISABLED", "S 1 0 0",
                     "S 2 0 0 x 0 0 0 0 0", "S 2 5 0 0 0 0 0 0 0"):
            with self.subTest(line=line):
                self.assertIsNone(parse_status(line))

    def test_link_only_sends_hello_and_status(self):
        link = Mock()
        boot = b"KENNY_SIDE_V3 READY_DISABLED\n"
        hello = b"KENNY_SIDE_V3 115200 TWO_MOTORS ENCODER_X4 SPEED_CTRL WATCHDOG_200MS\n"
        status = b"S 42 0 0 0 0 0 0 0 0\n"
        link.read_until.side_effect = [boot, hello, b"ignored\n", status]
        stop = Event()
        self.assertEqual(firmware_info(link, stop), hello.decode().strip())
        self.assertEqual(read_status(link, stop), (status.decode().strip(), Status(42, 0, 0, 0, 0, 0, 0, 0, 0)))
        self.assertEqual(link.write.call_args_list, [call(b"HELLO\n"), call(b"STATUS\n")])

    def test_port_selection_rejects_ambiguous_and_known_lidar_paths(self):
        for port in ("/dev/ttyUSB1", "/dev/serial/by-id/duplicate",
                     "/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2.3:1.0-port0",
                     "/dev/serial/by-path/platform-xhci-hcd.0-usbv2-0:2.3:1.0-port0",
                     "/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2.3:1.0-port0"):
            with self.subTest(port=port), self.assertRaises(ValueError):
                board_path(port)

    def test_rpm_from_firmware_clock_with_signed_counts(self):
        first = Status(100, 0, 0, 20, 20, 0, 0, 0, 0)
        second = Status(200, 0, 0, 86, -13, 0, 0, 0, 0)
        a, b = rpm_between(first, second, 660)
        self.assertAlmostEqual(a, 60)
        self.assertAlmostEqual(b, -30)
        self.assertEqual(tuple(round(v) for v in rpm_between(first, second, KENNY_COUNTS_PER_REV)), (30, -15))
        self.assertIsNone(rpm_between(second, first, 660))

    def test_matcher_adds_pwm_for_slower_wheel_and_caps_both_directions(self):
        slow, _ = matched_pwm(40, 20, 0, 0.05, 110)
        fast, _ = matched_pwm(40, 50, 0, 0.05, 110)
        self.assertGreater(slow, fast)
        self.assertEqual(matched_pwm(-80, 0, 0, 0.05, 75)[0], -75)
        self.assertEqual(matched_pwm(0, 0, 10, 0.05, 75), (0, 0))

    def test_profile_breakaway_respects_cap_direction_and_inactive_wheel(self):
        profile = KENNY_SPEED_PROFILES[0][1]
        self.assertEqual(breakaway_pwm(35, 68, profile), 68)
        self.assertEqual(breakaway_pwm(-35, 75, profile), -75)
        self.assertEqual(breakaway_pwm(0, 75, profile), 0)

    def test_high_rpm_target_and_pwm_ceiling_ramp_in_both_directions(self):
        self.assertEqual(rpm_ramp(22, 75, 0), (22, 75))
        self.assertEqual(rpm_ramp(180, 150, 0), (18, 75))
        self.assertEqual(rpm_ramp(-180, 150, 1.08), (-99, 112))
        self.assertEqual(rpm_ramp(180, 150, 2.2), (180, 150))
        self.assertEqual(rpm_ramp(180, 60, 5), (180, 60))
        self.assertEqual(rpm_trip_limit(180), 215)

    def test_high_target_starts_with_calibrated_breakaway_and_reports_mapped_encoder(self):
        profile = KENNY_SPEED_PROFILES[0][0]
        self.assertEqual(initial_rpm_pwm(180, 191, profile), 72)
        self.assertEqual(initial_rpm_pwm(180, 60, profile), 60)
        self.assertEqual(initial_rpm_pwm(0, 191, profile), 0)
        self.assertEqual(encoder_fault((0, 4), (0, 5), False), "Encoder error: M2 (C1: 4 → 5)")
        self.assertEqual(encoder_fault((0, 4), (0, 5), True), "Encoder error: M1 (C1: 4 → 5)")

    def test_rpm_start_together_assigns_same_deadline_to_all_four_wheels(self):
        left, right = DrivePlan("L", (18, 18), False), DrivePlan("R", (18, 18), True)
        run = HoldRun((left, right), "RPM", 1320, 75, start_together=True)
        run.schedule_start()
        self.assertEqual(run.wheel_onsets(left) + run.wheel_onsets(right), (run.start_at,) * 4)

        staggered = HoldRun((left, right), "RPM", 1320, 75)
        staggered.schedule_start()
        start = staggered.start_at
        for found, expected in zip(staggered.wheel_onsets(left) + staggered.wheel_onsets(right),
                                   (start, start + 0.62, start + 0.31, start + 0.93)):
            self.assertAlmostEqual(found, expected)

    def test_guarded_command_sequence_only_drives_selected_motor_and_stops(self):
        link = Mock()
        link.read_until.side_effect = [
            b"OK STOP\n", b"S 1 0 0 0 0 0 0 0 0\n",
            b"OK SIDE L\n", b"OK ARM\n", b"S 2 1 0 0 0 0 0 0 0\n",
            b"S 3 1 1 0 0 0 0 -80 0\n",
        ]
        left, right = DrivePlan("L", (-90, 0), False), DrivePlan("R", (0, 0), False)
        run = HoldRun((left, right), "PWM", 660, 80)
        drive_board(link, run, left, lambda _raw, _state: run.cancel())
        self.assertEqual([args[0] for args, _ in link.write.call_args_list],
                         [b"STOP\n", b"STATUS\n", b"SIDE L\n", b"ARM\n", b"STATUS\n",
                          b"P 1 -80 0\n", b"STATUS\n", b"STOP\n"])

    def test_no_drive_when_arm_not_confirmed(self):
        link = Mock()
        link.read_until.side_effect = [b"S 1 0 0 0 0 0 0 0 0\n", b"OK SIDE L\n", b"S 2 0 0 0 0 0 0 0 0\n"]
        left, right = DrivePlan("L", (50, 0), True), DrivePlan("R", (0, 0), False)
        run = HoldRun((left, right), "PWM", 660, 110)
        with self.assertRaisesRegex(ValueError, "armed board"):
            drive_board(link, run, left, Mock())
        sent = [args[0] for args, _ in link.write.call_args_list]
        self.assertFalse(any(command.startswith(b"P ") for command in sent))
        self.assertEqual(sent[-1], b"STOP\n")

    def test_both_boards_run_only_after_group_ready(self):
        left, right = DrivePlan("L", (60, 0), False), DrivePlan("R", (0, 47), False)
        run = HoldRun((left, right), "PWM", 660, 110)
        received = Barrier(2)

        def session(plan, pwm):
            link = Mock()
            link.read_until.side_effect = [
                b"S 1 0 0 0 0 0 0 0 0\n", f"OK SIDE {plan.side}\n".encode(),
                b"S 2 1 0 0 0 0 0 0 0\n", f"S 3 1 1 0 0 0 0 {pwm}\n".encode(),
            ]

            def publish(_raw, _state):
                received.wait(0.5)
                run.cancel()

            drive_board(link, run, plan, publish)
            return link

        with ThreadPoolExecutor(max_workers=2) as executor:
            l_job = executor.submit(session, left, "60 0")
            r_job = executor.submit(session, right, "0 47")
            self.assertIn(call(b"P 1 60 0\n"), l_job.result().write.call_args_list)
            self.assertIn(call(b"P 1 0 47\n"), r_job.result().write.call_args_list)


class DashboardUiTests(unittest.TestCase):
    def test_setup_shared_rpm_role_mapping_and_stop(self):
        try:
            root = tk.Tk()
        except tk.TclError:
            self.skipTest("Tk requires a display")
        with patch("scripts.pi5_esp32_dashboard.monitor"):
            app = Dashboard(root, tuple(Path(port) for port in DEFAULT_PORTS))
        try:
            root.update_idletasks()
            app.render_drive()
            self.assertEqual(app.cpr.get(), "1320")
            self.assertTrue(app.motion_buttons[0].instate(["disabled"]))
            self.assertIn("left wheels", app.next_step.get())

            app.left_board.set("USB 2.2")
            app.assignment_changed()
            app.select_wheels((0, 1, 3))
            app.mode.set("RPM")
            app.shared_rpm.set("48")
            app.change_mode()
            root.geometry("820x610")
            root.update_idletasks()
            hold = app.motion_buttons[0]
            self.assertTrue(hold.winfo_viewable())
            self.assertLessEqual(hold.winfo_rooty() - root.winfo_rooty() + hold.winfo_height(), root.winfo_height())
            self.assertFalse(app.motion_buttons[-1].winfo_manager())
            self.assertTrue(app.wheel_fields[0].instate(["disabled"]))
            status = Status(100, 0, 0, 0, 0, 0, 0, 0, 0)
            app.latest = [(time.monotonic(), "", status)] * 2
            app.confirm.set(True)
            app.render_drive()
            self.assertFalse(app.motion_buttons[0].instate(["disabled"]))
            plans, mode, _, _ = app.drive_setup(-1)
            self.assertEqual(mode, "RPM")
            self.assertEqual([(plan.side, plan.targets) for plan in plans], [("R", (0, -48)), ("L", (-48, -48))])
            app.start_motion(1)
            run = app.run
            self.assertIsNotNone(run)
            app.cancel_from_ui()
            self.assertTrue(run.stop.is_set())
            self.assertFalse(app.confirm.get())
            self.assertTrue(all(request.is_set() for request in app.stop_requests))
            app.confirm.set(True)
            app.shared_rpm.set("180")
            app.latest = [(time.monotonic(), "", status)] * 2
            plans, _, _, _ = app.drive_setup(1)
            self.assertEqual([p.targets for p in plans], [(0, 180), (180, 180)])
            app.shared_rpm.set("181")
            with self.assertRaisesRegex(ValueError, "180"):
                app.drive_setup(1)
            app.independent_rpm.set(True)
            app.change_mode()
            self.assertTrue(app.motion_buttons[-1].winfo_manager())
            self.assertFalse(app.wheel_fields[0].instate(["disabled"]))
            app.left_board.set("USB 2.1")
            app.assignment_changed()
            app.confirm.set(True)
            app.independent_rpm.set(False)
            app.shared_rpm.set("18")
            app.change_mode()
            app.latest = [(time.monotonic(), "", status)] * 2
            plans, _, cpr, _ = app.drive_setup(1)
            self.assertEqual(cpr, 1320)
            self.assertEqual(tuple(plan.profiles for plan in plans),
                             (KENNY_SPEED_PROFILES[0], (None, KENNY_SPEED_PROFILES[1][1])))
            app.select_wheels((0, 1, 2, 3))
            app.independent_rpm.set(True)
            for field, target in zip(app.rpm_targets, (18, 60, 180, 180)):
                field.set(str(target))
            app.change_mode()
            plans, _, _, _ = app.drive_setup(1)
            self.assertEqual(tuple(plan.profiles for plan in plans), KENNY_SPEED_PROFILES)
            app.start_together.set(True)
            app.change_start_mode()
            self.assertFalse(app.confirm.get())
            app.confirm.set(True)
            app.start_motion(1)
            self.assertTrue(app.run.start_together)
            app.stop_motion()
            defaults = app.current_defaults()
            self.assertTrue(app.confirm.get())
            app.apply_defaults(defaults)
            self.assertFalse(app.confirm.get())
            self.assertIsNone(app.run)
            self.assertEqual(app.current_defaults(), defaults)
        finally:
            app.close()
