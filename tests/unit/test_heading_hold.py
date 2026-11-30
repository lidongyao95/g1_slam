"""Keyboard walking keeps the heading it had when the key went down."""
import importlib.util
import math
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('operator_cli', ROOT / 'sim/operator_cli.py')
operator_cli = importlib.util.module_from_spec(spec)
spec.loader.exec_module(operator_cli)
correct = operator_cli.heading_correction


class HeadingHold(unittest.TestCase):
    def test_no_error_no_turn(self):
        self.assertEqual(correct(1.2, 1.2), 0.)

    def test_turns_back_towards_the_target(self):
        self.assertGreater(correct(0., -.05), 0.)
        self.assertLess(correct(0., .05), 0.)

    def test_takes_the_short_way_across_pi(self):
        self.assertGreater(correct(-math.pi + .05, math.pi - .05), 0.)
        self.assertLess(correct(math.pi - .05, -math.pi + .05), 0.)

    def test_correction_is_limited(self):
        self.assertEqual(correct(0., -2.), operator_cli.YAW_LIMIT)
        self.assertEqual(correct(0., 2.), -operator_cli.YAW_LIMIT)


if __name__ == '__main__':
    unittest.main()
