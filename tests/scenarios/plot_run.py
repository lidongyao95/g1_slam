#!/usr/bin/env python3
"""Draw one navigation run on its map, or convert recorded stills to PNG.

  plot_run.py RESULT.json MAP_DIR OUT.png     trajectory of a nav_goal.py run over the map
  plot_run.py --stills FRAMES_DIR             frame-*.ppm written by sim/recorder.py -> PNG
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml


def read_ppm(path):
    with open(path, 'rb') as stream:
        assert stream.readline().strip() == b'P6'
        width, height = map(int, stream.readline().split())
        stream.readline()
        return np.frombuffer(stream.read(), dtype=np.uint8).reshape(height, width, 3)


def read_map(map_dir):
    info = yaml.safe_load((map_dir / 'map.yaml').read_text())
    with open(map_dir / info['image'], 'rb') as stream:
        assert stream.readline().strip() == b'P5'
        width, height = map(int, stream.readline().split())
        stream.readline()
        image = np.frombuffer(stream.read(), dtype=np.uint8).reshape(height, width)
    x0, y0 = info['origin'][:2]
    extent = (x0, x0 + width * info['resolution'], y0, y0 + height * info['resolution'])
    return image, extent


def plot(result_path, map_dir, out):
    result = json.loads(Path(result_path).read_text())
    image, extent = read_map(Path(map_dir))
    # Trace rows: time, truth x y z, odometry x y, confidence, gate, localized x y.
    rows = [row for row in result.get('trace', []) if len(row) >= 10 and row[8] is not None]
    figure, axis = plt.subplots(figsize=(9, 9 * (extent[3] - extent[2]) / (extent[1] - extent[0]) + 1))
    axis.imshow(image, cmap='gray', extent=extent, vmin=0, vmax=255)
    if rows:
        xs, ys = [row[8] for row in rows], [row[9] for row in rows]
        axis.plot(xs, ys, color='#1f6feb', linewidth=2.2, label='walked path')
        axis.plot(xs[0], ys[0], 'o', color='#1f6feb', markersize=9, label='start')
    if result.get('closest_at'):
        cx, cy, gap = result['closest_at']
        axis.plot(cx, cy, 'x', color='#bf8700', markersize=13, markeredgewidth=3, label=f'closest ({gap:.2f} m)')
    gx, gy = result['goal'][:2]
    axis.plot(gx, gy, '*', color='#d1242f', markersize=18, label='goal')
    facts = [f"status {'reached' if result.get('goal_succeeded') else result.get('goal_status')}"]
    for key, text in (('duration_s', '{} s'), ('distance_m', '{} m'), ('mean_speed_mps', '{} m/s mean'),
                      ('min_clearance_m', 'closest {} m'), ('contact_steps', '{} contact steps')):
        if result.get(key) is not None:
            facts.append(text.format(result[key]))
    axis.set_title(' · '.join(facts), fontsize=11)
    axis.set_xlabel('x (m)')
    axis.set_ylabel('y (m)')
    axis.legend(loc='upper right', fontsize=9)
    figure.tight_layout()
    figure.savefig(out, dpi=110)


def stills(directory):
    for path in sorted(Path(directory).glob('frame-*.ppm')):
        plt.imsave(path.with_suffix('.png'), read_ppm(path))
        path.unlink()


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--stills':
        stills(sys.argv[2])
    elif len(sys.argv) == 4:
        plot(*sys.argv[1:])
    else:
        sys.exit(__doc__)
