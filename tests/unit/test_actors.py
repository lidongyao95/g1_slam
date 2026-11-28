"""Scripted people: they keep to their script, except that they do not walk into the robot."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim'))
from actors import Cast          # noqa: E402
from movers import Mover         # noqa: E402

ORIGIN = {'x': 0., 'y': 0., 'yaw': 0.}


def walk(robot, seconds=5.):
    """Someone walks 4 m along x at 0.8 m/s; returns how far they got with the robot at `robot`."""
    cast = Cast([Mover('table', [(9., 9., 0)]), Mover('person', [(0., 0., 0), (4., 0., 0)], speed=.8)], ORIGIN)
    cast.start(0.)
    now = 0.
    while now < seconds:
        now += 0.01
        cast.advance(now, robot)
    return cast.positions(now)[1][0]


class GivingWay(unittest.TestCase):
    def test_walks_the_script_when_the_robot_is_elsewhere(self):
        self.assertAlmostEqual(walk((2., 3.)), 4., delta=0.1)

    def test_stops_short_of_a_robot_in_the_way(self):
        reached = walk((2., 0.))
        self.assertLess(reached, 2. - 0.6)
        self.assertGreater(reached, 0.8)

    def test_goes_on_when_the_robot_is_behind(self):
        self.assertAlmostEqual(walk((-0.5, 0.)), 4., delta=0.1)


if __name__ == '__main__':
    unittest.main()
