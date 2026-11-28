#!/usr/bin/env python3
"""Scene helpers for sim/run.sh: list scenes, make a point cloud from scene geometry,
and convert between scene coordinates and the frame of a saved map.

A map made by walking (FAST-LIO) has its origin where the robot stood when mapping began.
A map made here from geometry uses scene coordinates directly. Each map directory records
which one it is in origin.json.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

import scenes

IMU_HEIGHT = 0.793      # pelvis IMU above the floor when the robot stands


def surface_points(scene, spacing=0.025):
    """Sample the floor and every box face, as a lidar map of the empty scene would look.

    The spacing is half the map resolution so every wall cell receives a point."""
    x0, x1, y0, y1 = scene.floor
    xs, ys = np.meshgrid(np.arange(x0, x1, .08), np.arange(y0, y1, .08))
    points = [np.column_stack([xs.ravel(), ys.ravel(), np.zeros(xs.size)])]
    for box in scene.boxes:
        centre = np.array([box.x, box.y, box.height / 2])
        half = np.array([box.half_x, box.half_y, box.height / 2])
        for axis in range(3):
            a, b = [i for i in range(3) if i != axis]
            u, v = np.meshgrid(np.arange(-half[a], half[a] + spacing / 2, spacing),
                               np.arange(-half[b], half[b] + spacing / 2, spacing))
            for sign in (-1, 1):
                if axis == 2 and sign < 0:
                    continue                      # the underside rests on the floor
                face = np.tile(centre, (u.size, 1))
                face[:, axis] += sign * half[axis]
                face[:, a] += u.ravel()
                face[:, b] += v.ravel()
                points.append(face)
    return np.concatenate(points)


def write_pcd(path, points):
    header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
              f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii\n')
    with open(path, 'w') as stream:
        stream.write(header)
        np.savetxt(stream, points, fmt='%.4f')


def read_origin(map_dir):
    """Pose of the map origin in scene coordinates (x, y, yaw) and its height above the floor."""
    path = Path(map_dir) / 'origin.json'
    if path.is_file():
        return json.loads(path.read_text())
    return {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'height': IMU_HEIGHT}     # maps saved before origin.json existed


def to_map(origin, x, y, yaw=0.0):
    dx, dy = x - origin['x'], y - origin['y']
    c, s = math.cos(origin['yaw']), math.sin(origin['yaw'])
    return c * dx + s * dy, -s * dx + c * dy, yaw - origin['yaw']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list', help='print the scene names')
    start = commands.add_parser('start', help='print the start pose of a scene: x y yaw')
    start.add_argument('scene')
    cloud = commands.add_parser('cloud', help='write map.pcd and origin.json from scene geometry')
    cloud.add_argument('scene')
    cloud.add_argument('map_dir', type=Path)
    which = commands.add_parser('scene', help='print the scene a saved map belongs to')
    which.add_argument('map_dir', type=Path)
    origin = commands.add_parser('origin', help='record where a walked map began')
    origin.add_argument('scene')
    origin.add_argument('map_dir', type=Path)
    origin.add_argument('pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    initial = commands.add_parser('initial', help='print the localization start for a spawn pose: x y z yaw_degrees')
    initial.add_argument('map_dir', type=Path)
    initial.add_argument('pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    goal = commands.add_parser('goal', help='print a named goal of a scene in map coordinates: x y')
    goal.add_argument('scene')
    goal.add_argument('map_dir', type=Path)
    goal.add_argument('name')
    args = parser.parse_args()

    if args.command == 'list':
        print(' '.join(scenes.SCENES))
    elif args.command == 'start':
        print(*scenes.load(args.scene).start)
    elif args.command == 'cloud':
        args.map_dir.mkdir(parents=True, exist_ok=True)
        write_pcd(args.map_dir / 'map.pcd', surface_points(scenes.load(args.scene)))
        (args.map_dir / 'origin.json').write_text(json.dumps(
            {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'height': 0.0, 'scene': args.scene, 'source': 'geometry'}))
    elif args.command == 'origin':
        x, y, yaw = args.pose
        (args.map_dir / 'origin.json').write_text(json.dumps(
            {'x': x, 'y': y, 'yaw': yaw, 'height': IMU_HEIGHT, 'scene': args.scene, 'source': 'walked'}))
    elif args.command == 'scene':
        print(read_origin(args.map_dir).get('scene', 'room'))
    elif args.command == 'initial':
        origin_pose = read_origin(args.map_dir)
        x, y, yaw = to_map(origin_pose, *args.pose)
        print(f'{x:.6f} {y:.6f} {IMU_HEIGHT - origin_pose["height"]:.6f} {math.degrees(yaw):.6f}')
    elif args.command == 'goal':
        scene = scenes.load(args.scene)
        if args.name not in scene.goals:
            parser.error(f'scene {args.scene} has goals: {", ".join(scene.goals)}')
        x, y, _ = to_map(read_origin(args.map_dir), *scene.goals[args.name])
        print(f'{x:.6f} {y:.6f}')


if __name__ == '__main__':
    main()
