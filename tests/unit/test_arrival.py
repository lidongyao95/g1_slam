"""A run counts as arrived only if the robot really stands at the goal."""
import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('nav_goal', ROOT / 'tests/scenarios/nav_goal.py')
nav_goal = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nav_goal)


class Arrival(unittest.TestCase):
    def test_goal_is_in_the_map_and_truth_in_the_scene(self):
        origin = {'x': 1.5, 'y': 1.5, 'yaw': 0.}
        self.assertAlmostEqual(nav_goal.distance_from_goal((16.5, 10.5), (15., 9.), origin), 0.)
        self.assertAlmostEqual(nav_goal.distance_from_goal((16.5, 9.5), (15., 9.), origin), 1.)

    def test_a_turned_map(self):
        origin = {'x': 0., 'y': 0., 'yaw': 1.5707963267948966}
        self.assertAlmostEqual(nav_goal.distance_from_goal((0., 2.), (2., 0.), origin), 0., places=6)

    def test_the_tolerance_covers_a_moved_goal_but_not_a_false_arrival(self):
        self.assertGreater(nav_goal.ARRIVAL_TOLERANCE, .75)
        self.assertLess(nav_goal.ARRIVAL_TOLERANCE, 1.5)


if __name__ == '__main__':
    unittest.main()
