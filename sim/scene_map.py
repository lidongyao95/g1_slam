#!/usr/bin/env python3
"""Scene helpers for sim/run.sh: list scenes, and convert between scene coordinates
and the frame of a saved map.

A FAST-LIO map has its origin where the robot's IMU was when mapping began. Each map
directory records that pose in origin.json, so a later run can start anywhere in the scene.
"""
import argparse
import json
import math
from pathlib import Path

import gantry
import scenes

IMU_HEIGHT = 0.793      # pelvis IMU above the floor when the robot stands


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
    corridor = commands.add_parser('corridor', help='print the narrowest corridor width of a scene, or nothing')
    corridor.add_argument('scene')
    which = commands.add_parser('scene', help='print the scene a saved map belongs to')
    which.add_argument('map_dir', type=Path)
    origin = commands.add_parser('origin', help='record where mapping began')
    origin.add_argument('scene')
    origin.add_argument('map_dir', type=Path)
    origin.add_argument('pose', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    origin.add_argument('--gantry', action='store_true', help='the robot hung from the gantry, slightly raised')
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
    elif args.command == 'corridor':
        width = scenes.load(args.scene).corridor
        print(width if width else '')
    elif args.command == 'start':
        print(*scenes.load(args.scene).start)
    elif args.command == 'origin':
        x, y, yaw = args.pose
        (args.map_dir / 'origin.json').write_text(json.dumps(
            {'x': x, 'y': y, 'yaw': yaw, 'height': IMU_HEIGHT + (gantry.LIFT if args.gantry else 0.),
             'scene': args.scene, 'source': 'gantry' if args.gantry else 'walked'}))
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
