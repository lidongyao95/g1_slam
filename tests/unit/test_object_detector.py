"""The detector tells people from other things, on points made up to look like each kind of object."""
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

    def test_panel_round_table_and_box_are_obstacles(self):
        self.assertEqual(name(block(.5, .02, .8)), 'obstacle')
        self.assertEqual(name(np.vstack([disc(.45, .75), side(.05, .2, .7, 40)])), 'obstacle')
        self.assertEqual(name(block(.35, .35, .75)), 'obstacle')

    def test_tall_wide_block_is_not_a_person(self):
        self.assertEqual(name(block(.35, .35, 1.5)), 'obstacle')

    def test_a_tall_board_on_edge_is_not_a_person(self):
        self.assertEqual(name(block(.3, .02, 1.6)), 'obstacle')

    def test_something_long_and_thick_is_an_obstacle(self):
        self.assertEqual(name(block(1.2, .4, 1.0)), 'obstacle')

    def test_anything_that_moved_is_a_person(self):
        self.assertEqual(name(block(.35, .35, .75), moved=True), 'person')

    def test_names_do_not_depend_on_which_way_the_object_faces(self):
        for turn in np.linspace(0, np.pi, 7):
            self.assertEqual(name(block(.5, .02, .8), turn), 'obstacle')
            self.assertEqual(name(np.vstack([side(.22, .2, 1.6, arc=2 * np.pi), disc(.12, 1.7, 60)]), turn), 'person')


class Grouping(unittest.TestCase):
    def test_two_objects_apart_are_two_groups(self):
        a, b = disc(.3, .7, 200), disc(.3, .7, 200) + [2., 0., 0.]
        points = np.vstack([a, b])
        self.assertEqual(len(detector.group(points[:, :2], points[:, 2])), 2)

    def test_a_few_stray_points_are_ignored(self):
        points = np.array([[0., 0., .5], [5., 5., .5], [9., 1., .5]])
        self.assertEqual(detector.group(points[:, :2], points[:, 2]), [])


class Remembering(unittest.TestCase):
    def test_views_from_two_sides_fill_in_a_box(self):
        tracks = detector.Tracks()
        front = block(.35, .35, .75)[600:]                 # only the face towards the lidar
        flank = front[:, [1, 0, 2]]                        # later, the face round the corner
        _, first, _ = tracks.update(front[:, :2], front[:, 2], 0.)
        self.assertLess(first['width'], 0.15)              # one face alone is thin
        for step in range(1, 30):                          # the robot has walked round; only the flank shows
            _, both, walked = tracks.update(flank[:, :2], flank[:, 2], 0.2 * step)
        self.assertEqual(len(tracks.items), 1)
        self.assertGreater(both['width'], 0.6)
        self.assertFalse(walked)
        self.assertEqual(detector.classify(both, walked), 'obstacle')

    def test_something_that_leaves_where_it_was_has_walked(self):
        tracks = detector.Tracks()
        person = np.vstack([side(.22, .2, 1.6), disc(.12, 1.7, 60)])
        walked = False
        for step in range(40):                             # 0.8 m/s, seen five times a second
            moved = person + [0.16 * step, 0., 0.]
            _, shape, walked = tracks.update(moved[:, :2], moved[:, 2], 0.2 * step)
        self.assertTrue(walked)
        self.assertEqual(len(tracks.items), 1)
        self.assertLess(shape['length'], 2.5)              # the trail behind them is dropped

    def test_someone_standing_still_has_not_walked(self):
        tracks = detector.Tracks()
        person = np.vstack([side(.22, .2, 1.6), disc(.12, 1.7, 60)])
        for step in range(40):
            _, shape, walked = tracks.update(person[:, :2], person[:, 2], 0.2 * step)
        self.assertFalse(walked)
        self.assertEqual(detector.classify(shape, walked), 'person')

    def test_restless_three_times_running_makes_it_alive(self):
        tracks = detector.Tracks()
        box = block(.35, .35, .75)
        key, shape, _ = tracks.update(box[:, :2], box[:, 2], 0.)
        self.assertFalse(tracks.alive(key, True))
        self.assertFalse(tracks.alive(key, False))         # one calm look starts the count again
        self.assertFalse(tracks.alive(key, True))
        self.assertFalse(tracks.alive(key, True))
        self.assertTrue(tracks.alive(key, True))
        self.assertTrue(tracks.alive(key, False))          # and it stays alive

    def test_by_motion_alone_a_still_person_shape_is_an_obstacle(self):
        person = np.vstack([side(.22, .2, 1.6), disc(.12, 1.7, 60)])
        shape = detector.measure(person[:, :2], person[:, 2])
        self.assertEqual(detector.classify(shape, False, 'motion'), 'obstacle')
        self.assertEqual(detector.classify(shape, True, 'motion'), 'person')
        self.assertEqual(detector.classify(shape, False, 'both'), 'person')

    def test_an_empty_place_in_view_is_forgotten_but_one_beside_the_robot_is_kept(self):
        tracks = detector.Tracks()
        box = block(.35, .35, .75)
        for offset in (3., 0.8):                           # one in plain view, one right beside the robot
            there = box + [offset, 0., 0.]
            key, _, _ = tracks.update(there[:, :2], there[:, 2], 0.)
            tracks.items[key]['kind'] = 'obstacle'
        tracks.forget(2., sensor=np.array([0., 0.]))
        self.assertEqual(len(tracks.items), 1)
        self.assertLess(list(tracks.items.values())[0]['shape']['centre'][0], 1.2)

    def test_far_points_near_a_wall_are_left_to_the_map(self):
        class Map(detector.StaticMap):
            def __init__(self):
                self.resolution, self.origin, self.floor = 0.05, np.array([0., 0.]), 0.
                wall = np.ones((40, 200), dtype=bool)
                wall[0] = False                            # a wall along y = 0
                self.to_wall = detector.ndimage.distance_transform_edt(wall) * self.resolution
        points = np.array([[1., 0.16, 1.], [4.8, 0.16, 1.]]) # both 12 to 15 cm from the wall
        kept, _ = Map().new_points(points, sensor=(0., 0.16))
        self.assertEqual(len(kept), 1)                     # the near one counts, the far one does not
        self.assertAlmostEqual(kept[0][0], 1.)


if __name__ == '__main__':
    unittest.main()
