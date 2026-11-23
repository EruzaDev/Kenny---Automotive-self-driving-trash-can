import unittest

from scripts.pi5_verify_drive_watchdog import check_board


class SimulatedBoard:
    port = "simulated"

    def __init__(self, timeout=0.2, pwm=0, acknowledge=True):
        self.now = 1.0
        self.writes = []
        self.armed = 0
        self.sequence = 0
        self.last_command = None
        self.timeout = timeout
        self.pwm = pwm
        self.acknowledge = acknowledge

    def clock(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds

    def write(self, command):
        self.writes.append(command)
        if command == b"ARM\n":
            self.armed = 1
        elif command == b"STOP\n":
            self.armed = 0
            self.sequence = 0
        elif command == b"P 1 0 0\n" and self.acknowledge:
            self.sequence = 1
            self.last_command = self.now
        elif command != b"STATUS\n":
            if command != b"P 1 0 0\n":
                raise AssertionError(f"unexpected command {command!r}")

    def read_until(self, size):
        if self.last_command is not None and self.now - self.last_command >= self.timeout:
            self.armed = 0
        pwm = self.pwm if self.sequence else 0
        return f"S {int(self.now * 1000)} {self.armed} {self.sequence} 0 0 0 0 {pwm} 0\n".encode()


class DriveWatchdogTest(unittest.TestCase):
    def test_verifies_timeout_with_zero_pwm_only(self):
        board = SimulatedBoard()
        elapsed = check_board(board, board.clock, board.sleep)
        self.assertAlmostEqual(elapsed, 0.2, delta=0.02)
        self.assertEqual([s for s in board.writes if s.startswith(b"P ")], [b"P 1 0 0\n"])
        self.assertEqual(board.writes[-1], b"STOP\n")

    def test_stops_on_missing_watchdog_unacknowledged_command_or_nonzero_pwm(self):
        for board in (SimulatedBoard(timeout=100), SimulatedBoard(acknowledge=False), SimulatedBoard(pwm=1)):
            with self.subTest(board=board):
                with self.assertRaises(RuntimeError):
                    check_board(board, board.clock, board.sleep)
                self.assertEqual(board.writes[-1], b"STOP\n")
