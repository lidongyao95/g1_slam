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


def describe():
    """What each scene offers, as shown by `./g1_slam sim scenes`."""
    lines = []
    for name in scenes.SCENES:
        scene = scenes.load(name)
        obstacles = []
        if scene.obstacle:
            where = f'（放在去 {scene.obstacle_goal} 的路上）' if scene.obstacle_goal else ''
            obstacles.append(f'--obstacle-after{where}')
        if scene.moving_obstacle:
            obstacles.append('--moving-obstacle')
        lines += [name,
                  f'  目标（--goal）：{"、".join(scene.goals) or "没有，用 --goal X Y"}',
                  f'  人物组（--actors）：{"、".join(scene.actors) or "没有"}',
                  f'  障碍：{"、".join(obstacles) or "没有"}', '']
    return '\n'.join(lines).rstrip()


def check(scene_name, actors=None, goal=None, obstacle=False, moving_obstacle=False):
    """Why a scene cannot do what is asked, and a remark worth showing when it can."""
    scene = scenes.load(scene_name)
    offering = lambda attribute: '、'.join(name for name in scenes.SCENES if getattr(scenes.load(name), attribute))
    if actors and actors not in scene.actors:
        if not scene.actors:
            return f'场景 {scene_name} 没有人物组；有人物组的场景：{offering("actors")}', ''
        return f'场景 {scene_name} 没有人物组 {actors}；可选：{"、".join(scene.actors)}', ''
    if goal and goal not in scene.goals:
        return f'场景 {scene_name} 没有目标 {goal}；可选：{"、".join(scene.goals)}，或者写坐标 --goal X Y', ''
    if obstacle and not scene.obstacle:
        return f'场景 {scene_name} 不支持 --obstacle-after；支持的场景：{offering("obstacle")}', ''
    if moving_obstacle and not scene.moving_obstacle:
        return f'场景 {scene_name} 不支持 --moving-obstacle；支持的场景：{offering("moving_obstacle")}', ''
    if obstacle and goal and scene.obstacle_goal and goal != scene.obstacle_goal:
        return '', f'注意：这个场景的障碍放在去 {scene.obstacle_goal} 的路上，去 {goal} 不一定会遇到它'
    return '', ''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list', help='print the scene names')
    commands.add_parser('describe', help='print the goals, casts and obstacles of every scene')
    checking = commands.add_parser('check', help='refuse options the scene does not offer')
    checking.add_argument('scene')
    checking.add_argument('--actors')
    checking.add_argument('--goal')
    checking.add_argument('--obstacle', action='store_true')
    checking.add_argument('--moving-obstacle', action='store_true')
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
    elif args.command == 'describe':
        print(describe())
    elif args.command == 'check':
        problem, remark = check(args.scene, args.actors, args.goal, args.obstacle, args.moving_obstacle)
        print(problem or remark)
        raise SystemExit(2 if problem else 0)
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
