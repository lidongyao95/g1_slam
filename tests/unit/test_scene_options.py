"""A scene offers only the goals, casts and obstacles it declares; the launcher refuses the rest."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim'))
import scene_map
import scenes


class SceneOptions(unittest.TestCase):
    def test_what_a_scene_declares_is_accepted(self):
        for name in scenes.SCENES:
            scene = scenes.load(name)
            for goal in scene.goals:
                self.assertEqual(scene_map.check(name, goal=goal)[0], '', (name, goal))
            for cast in scene.actors:
                self.assertEqual(scene_map.check(name, actors=cast)[0], '', (name, cast))
            self.assertEqual(scene_map.check(name, obstacle=True)[0] == '', bool(scene.obstacle), name)
            self.assertEqual(scene_map.check(name, moving_obstacle=True)[0] == '', bool(scene.moving_obstacle), name)

    def test_what_it_does_not_declare_is_refused(self):
        self.assertIn('没有人物组', scene_map.check('room', actors='crowd')[0])
        self.assertIn('可选', scene_map.check('office', actors='crowd')[0])
        self.assertIn('没有目标', scene_map.check('plaza', goal='d')[0])
        self.assertIn('不支持', scene_map.check('office', obstacle=True)[0])
        self.assertIn('不支持', scene_map.check('office', moving_obstacle=True)[0])

    def test_obstacles_are_on_the_floor_and_block_a_goal_that_exists(self):
        for name in scenes.SCENES:
            scene = scenes.load(name)
            xmin, xmax, ymin, ymax = scene.floor
            for x, y in [scene.obstacle] * bool(scene.obstacle) + list(scene.moving_obstacle):
                self.assertTrue(xmin < x < xmax and ymin < y < ymax, name)
            if scene.obstacle_goal:
                self.assertIn(scene.obstacle_goal, scene.goals, name)

    def test_remark_when_the_obstacle_is_not_on_the_way(self):
        problem, remark = scene_map.check('plaza', goal='east', obstacle=True)
        self.assertEqual(problem, '')
        self.assertIn('across', remark)

    def test_listing_names_every_scene(self):
        listing = scene_map.describe()
        for name in scenes.SCENES:
            self.assertIn(name, listing)


if __name__ == '__main__':
    unittest.main()
