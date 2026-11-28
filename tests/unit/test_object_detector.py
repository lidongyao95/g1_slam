"""The detector's shape measurements and names, on points made up to look like each kind of object."""
import importlib.util
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('object_detector', ROOT / 'sim/object_detector.py')
detector = importlib.util.module_from_spec(spec)
spec.loader.exec_module(detector)
random = np.random.default_rng(1)


def disc(radius, z, count=400):
    r, a = radius * np.sqrt(random.random(count)), random.random(count) * 2 * np.pi
    return np.column_stack([r * np.cos(a), r * np.sin(a), np.full(count, z)])


def side(radius, low, high, count=300, arc=np.pi):
    """The half of a cylinder's wall that faces the lidar."""
    a = random.random(count) * arc
    return np.column_stack([radius * np.cos(a), radius * np.sin(a), low + random.random(count) * (high - low)])


def block(half_x, half_y, height, count=600):
    top = np.column_stack([(random.random(count) * 2 - 1) * half_x, (random.random(count) * 2 - 1) * half_y,
                           np.full(count, height)])
    face = np.column_stack([(random.random(count) * 2 - 1) * half_x, np.full(count, -half_y),
                            random.random(count) * height])
    return np.vstack([top, face])


def name(points, turn=0.5, moved=False):
    c, s = np.cos(turn), np.sin(turn)
    xy = points[:, :2] @ np.array([[c, s], [-s, c]]) + [3., -2.]
    return detector.classify(detector.measure(xy, points[:, 2]), moved)


class Names(unittest.TestCase):
    def test_person(self):
        self.assertEqual(name(np.vstack([side(.22, .2, 1.6), disc(.12, 1.7, 60)])), 'person')

    def test_panel(self):
        self.assertEqual(name(block(.5, .02, .8)), 'panel')

    def test_round_table(self):
        self.assertEqual(name(np.vstack([disc(.45, .75), side(.05, .2, .7, 40)])), 'table')

    def test_box(self):
        self.assertEqual(name(block(.35, .35, .75)), 'box')

    def test_tall_wide_block_is_a_box_not_a_person(self):
        self.assertEqual(name(block(.35, .35, 1.5)), 'box')

    def test_something_long_and_thick_is_unknown(self):
        self.assertEqual(name(block(1.2, .4, 1.0)), 'unknown')

    def test_anything_that_moved_is_a_person(self):
        self.assertEqual(name(block(.35, .35, .75), moved=True), 'person')

    def test_names_do_not_depend_on_which_way_the_object_faces(self):
        for turn in np.linspace(0, np.pi, 7):
            self.assertEqual(name(block(.5, .02, .8), turn), 'panel')
            self.assertEqual(name(block(.35, .35, .75), turn), 'box')


class Grouping(unittest.TestCase):
    def test_two_objects_apart_are_two_groups(self):
        a, b = disc(.3, .7, 200), disc(.3, .7, 200) + [2., 0., 0.]
        points = np.vstack([a, b])
        self.assertEqual(len(detector.group(points[:, :2], points[:, 2])), 2)

    def test_a_few_stray_points_are_ignored(self):
        points = np.array([[0., 0., .5], [5., 5., .5], [9., 1., .5]])
        self.assertEqual(detector.group(points[:, :2], points[:, 2]), [])


if __name__ == '__main__':
    unittest.main()
