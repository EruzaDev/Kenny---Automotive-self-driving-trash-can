import json
import unittest
from dataclasses import replace
from unittest.mock import patch

from scripts.pi5_wheel_odom import Status, StatusTimeout, checked_ticks, dashboard_pair, parse_status, poll, serial_pairs


class Link:
    port = "fake"

    def __init__(self, *replies):
        self.writes = []
        self.replies = iter(replies)

    def write(self, data):
        self.writes.append(data)

    def read_until(self, *, size):
        return next(self.replies)


class WheelOdometryTest(unittest.TestCase):
    def test_serial_requests_are_telemetry_only(self):
        link = Link(b"boot\n", b"KENNY_SIDE_V3 115200 TWO_MOTORS\n", b"S 123 0 0 10 -14 0 0 0 0\n")
        self.assertTrue(poll(link, identify=True).startswith("KENNY_SIDE_V3"))
        self.assertEqual(checked_ticks(poll(link), None, (1, -1), 1320), 12)
        self.assertEqual(link.writes, [b"HELLO\n", b"STATUS\n"])

    def test_status_validation(self):
        self.assertIsNone(parse_status("S 123 2 0 10 -14 0 0 0 0"))
        self.assertIsNone(parse_status("S invalid"))
        self.assertIsNone(parse_status("S -1 0 0 10 -14 0 0 0 0"))

    def test_partial_serial_reply_waits_for_newline(self):
        link = Link(b"S 120 0 1 4 ", b"-2 0 0 0 0", b"\n")
        self.assertEqual(poll(link).c1, -2)

    def test_mapping_retries_whole_pair_and_never_yields_stale_side(self):
        old = Status(1000, 0, 0, 0, 0, 0, 0, 0, 0)
        fresh = replace(old, uptime=1100)
        with patch("scripts.pi5_wheel_odom.poll", side_effect=[old, StatusTimeout("right"), fresh, fresh]), \
                patch("builtins.print"):
            _, pair = next(serial_pairs(("left", "right")))
        self.assertEqual(pair, (fresh, fresh))

    def test_mapping_fails_on_long_gap(self):
        with patch("scripts.pi5_wheel_odom.poll", side_effect=StatusTimeout("right")), \
                patch("scripts.pi5_wheel_odom.time.monotonic", side_effect=[0., 0., .41]):
            with self.assertRaisesRegex(RuntimeError, "400 ms"):
                next(serial_pairs(("left", "right")))

    def test_reject_discontinuous_or_unsafe_status(self):
        old = Status(1000, 0, 0, 0, 0, 0, 0, 0, 0)
        good = replace(old, uptime=1050, c0=10, c1=-10)
        self.assertEqual(checked_ticks(good, old, (1, -1), 1320), 10)
        for bad in (
            replace(good, armed=1), replace(good, pwm1=5), replace(good, uptime=10),
            replace(good, uptime=1600), replace(good, errors1=1), replace(good, c0=9999),
        ):
            with self.subTest(bad=bad), self.assertRaises(RuntimeError):
                checked_ticks(bad, old, (1, -1), 1320)

    def test_dashboard_pairs_use_confirmed_ports_and_reject_stale_data(self):
        armed = "S 123 1 1 10 -14 0 0 30 30"
        still = "S 123 0 0 10 14 0 0 0 0"
        rows = [["right", 40.04, still], ["left", 40.02, armed]]
        stamps, statuses = dashboard_pair(json.dumps(rows), ("left", "right"), 40.10, (0, 0))
        self.assertEqual(stamps, (40.02, 40.04))
        self.assertEqual(checked_ticks(statuses[0], None, (1, -1), 1320, dashboard=True), 12)
        self.assertIsNone(dashboard_pair(json.dumps(rows), ("left", "right"), 40.50, (0, 0)))
        self.assertIsNone(dashboard_pair(json.dumps(rows), ("left", "right"), 40.10, stamps))
        self.assertIsNone(dashboard_pair(json.dumps(rows), ("other", "right"), 40.10, (0, 0)))
        rows[0][1] = 39.80
        self.assertIsNone(dashboard_pair(json.dumps(rows), ("left", "right"), 40.10, (0, 0)))
