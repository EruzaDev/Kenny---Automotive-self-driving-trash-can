import unittest
from types import SimpleNamespace

from scripts.pi5_encoder_link_soak import record_delta


class EncoderLinkSoakTests(unittest.TestCase):
    def test_detects_new_errors_and_uptime_reset(self):
        old = SimpleNamespace(uptime=100, errors0=1, errors1=0)
        good = SimpleNamespace(uptime=120, errors0=1, errors1=0)
        bad = SimpleNamespace(uptime=130, errors0=2, errors1=0)
        reset = SimpleNamespace(uptime=5, errors0=0, errors1=0)
        self.assertEqual(record_delta(old, good), ((0, 0), False))
        self.assertEqual(record_delta(good, bad), ((1, 0), False))
        self.assertEqual(record_delta(bad, reset), ((-2, 0), True))


if __name__ == "__main__":
    unittest.main()
