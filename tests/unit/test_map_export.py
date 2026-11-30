"""The floor map keeps real obstacles and drops single stray points."""
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'shared/map'))
spec = importlib.util.spec_from_file_location('export_map', ROOT / 'shared/map/export_map.py')
export_map = importlib.util.module_from_spec(spec)
spec.loader.exec_module(export_map)


def cloud():
    """A 6 m x 6 m floor, a wall along one side, and two stray points in mid-air."""
    random = np.random.default_rng(3)
    floor = np.column_stack([random.uniform(-3, 3, 20000), random.uniform(-3, 3, 20000), np.zeros(20000)])
    wall = np.column_stack([random.uniform(-3, 3, 4000), np.full(4000, 3.), random.uniform(0, 2, 4000)])
    stray = np.array([[1., 1., 1.], [-2., .5, .8]])
    return np.vstack([floor, wall, stray])


def run(points, **options):
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        with (folder / 'map.pcd').open('w') as f:
            f.write(f'FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\n'
                    f'POINTS {len(points)}\nDATA ascii\n')
            np.savetxt(f, points, fmt='%.4f')
        export_map.export(folder / 'map.pcd', folder, .05, 0., dilate=0, **options)
        meta = json.loads((folder / 'metadata.json').read_text())
        width, height = meta['size']
        raw = (folder / 'map.pgm').read_bytes()
        image = np.frombuffer(raw[-width * height:], np.uint8).reshape(height, width)[::-1]
        return meta, image


def cell(meta, x, y):
    return int((y - meta['origin'][1]) / meta['resolution']), int((x - meta['origin'][0]) / meta['resolution'])


def bowl():
    """A 20 m x 20 m floor that sags by 0.5 m towards the far corner, with a wall on it there."""
    random = np.random.default_rng(5)
    x, y = random.uniform(-2, 18, 120000), random.uniform(-2, 18, 120000)
    sag = lambda x, y: -.00125 * (x * x + y * y)
    floor = np.column_stack([x, y, sag(x, y)])
    wx = random.uniform(14, 17, 6000)
    wall = np.column_stack([wx, np.full(6000, 15.), sag(wx, 15.) + random.uniform(0, 1.5, 6000)])
    return np.vstack([floor, wall])


class MapExport(unittest.TestCase):
    def test_local_floor_follows_a_bent_floor(self):
        meta, image = run(bowl(), floor_model='local')
        self.assertAlmostEqual(meta['floor_z'], 0., delta=.03)          # the floor where mapping began
        self.assertEqual(image[cell(meta, 10., 10.)], 254)
        self.assertEqual(image[cell(meta, 16., 12.)], 254)              # floor 0.5 m lower, still floor
        row = image[cell(meta, 15.5, 15.)[0]]
        self.assertGreater((row == 0).sum(), 40)                        # the wall on the low part stays
        self.assertLess((image == 0).sum(), 200)                        # and nothing else is an obstacle

    def test_one_floor_height_loses_a_bent_floor(self):
        meta, image = run(bowl())
        self.assertNotEqual(image[cell(meta, 0., 0.)], 254)             # what the local model is for

    def test_stray_points_do_not_become_obstacles(self):
        meta, image = run(cloud())
        self.assertEqual(meta['stray_cells_removed'], 2)
        self.assertEqual(image[cell(meta, 1., 1.)], 254)
        self.assertEqual(image[cell(meta, -2., .5)], 254)

    def test_the_wall_stays(self):
        meta, image = run(cloud())
        row = image[cell(meta, 0., 3.)[0]]
        self.assertGreater((row == 0).sum(), 100)

    def test_one_keeps_everything(self):
        meta, image = run(cloud(), min_points=1)
        self.assertEqual(meta['stray_cells_removed'], 0)
        self.assertEqual(image[cell(meta, 1., 1.)], 0)


if __name__ == '__main__':
    unittest.main()
