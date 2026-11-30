#!/usr/bin/env python3
"""Lightweight stand-in for the MuJoCo simulation, for testing navigation logic quickly.

It replaces physics, the walking policy, FAST-LIO and map localization with a few
lines of geometry: the robot is a disc that follows velocity commands the way the
walking sweep measured, the lidar is a 2-D ray cast, and the pose it reports is
the true pose with a little noise. Nav2 runs unchanged on top of it.

Use it to iterate on planning, control and behaviour-tree logic; confirm results
in the full simulation, which is the one that walks.
"""
import argparse
import array
import math
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Float32MultiArray
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

import scene_map
import scenes
from actors import Cast
from action_msgs.msg import GoalStatusArray
from visualization_msgs.msg import MarkerArray

ROOT = Path(__file__).resolve().parents[1]
STEP = 0.02                      # seconds of simulated time per tick
BODY_RADIUS = 0.32               # how far the walking body reaches from its centre
# How the walking robot answers commands, from tests/scenarios/walking_sweep.py:
# it reaches a commanded 0.8 m/s in about a second, walks sideways at 0.78 of the
# command and turns at 0.95 of it, and stands still below a command of 0.02.
ACCELERATION = np.array([0.9, 0.6, 2.0])
GAIN = np.array([1.0, 0.78, 0.95])
LIMITS = np.array([[-0.5, 1.0], [-0.5, 0.5], [-1.0, 1.0]])
SEE_OVER = 1.2                   # the lidar looks over anything lower than this (m)
LIDAR_RANGE = 8.0


def ray_hits(origin, directions, rectangles):
    """Distance along each ray to each axis-aligned rectangle (inf where it misses)."""
    if len(rectangles) == 0:
        return np.full((len(directions), 0), np.inf)
    low = rectangles[:, :2] - rectangles[:, 2:4]
    high = rectangles[:, :2] + rectangles[:, 2:4]
    with np.errstate(divide='ignore', invalid='ignore'):
        inverse = 1. / directions
        t1 = (low[None] - origin) * inverse[:, None]
        t2 = (high[None] - origin) * inverse[:, None]
    near = np.nanmax(np.minimum(t1, t2), axis=2)
    far = np.nanmin(np.maximum(t1, t2), axis=2)
    return np.where((near <= far) & (near > 0), near, np.inf)


class LiteSim(Node):
    def __init__(self, scene, map_dir, start, rate, noise, actors=None):
        super().__init__('g1_lite_sim')
        self.scene = scene
        self.origin = scene_map.read_origin(map_dir)
        self.cast = Cast(scene.actors[actors], self.origin) if actors else None
        self.objects_pub = self.create_publisher(MarkerArray, '/g1_sim/objects', 10)
        # What a detector would report: only the people and boxes the lidar can see.
        self.detected_pub = self.create_publisher(MarkerArray, '/g1/objects', 10)
        self.create_service(Trigger, '/g1/actors_start', self.start_actors)
        # People set off with the first goal, whether it comes from --goal or from RViz.
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_goal_status, 10)
        self.rate = rate
        self.noise = noise
        self.random = np.random.default_rng(0)
        self.time = 0.
        self.pose = np.array(start, dtype=float)          # x, y, yaw in scene coordinates
        self.velocity = np.zeros(3)                       # forward, sideways, yaw rate
        self.command = np.zeros(3)
        self.command_time = -1.
        self.nav_enabled = False
        self.contacts = 0
        self.rectangles = np.array([(b.x, b.y, b.half_x, b.half_y, b.height) for b in scene.boxes])
        self.obstacle_active = False
        self.obstacle = np.array([*(scene.obstacle or scene.start[:2]), .35, .35, 1.5])
        angles = np.linspace(-np.pi, np.pi, 360, endpoint=False)
        self.ray_angles = angles
        domain = os.environ.get('ROS_DOMAIN_ID', '72')
        # The operator tools read the walking controller's state from this file; 3 means walking.
        self.status_path = ROOT / f'.deps/g1-controller/status-{domain}.txt'
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.truth_pub = self.create_publisher(PoseStamped, '/g1_sim/ground_truth', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/cloud_registered_body_1', 10)
        self.confidence_pub = self.create_publisher(Float32, '/localization_3d_confidence', 10)
        self.released_pub = self.create_publisher(Bool, '/g1/released', 10)
        self.ready_pub = self.create_publisher(Bool, '/g1/nav_ready', 10)
        self.obstacle_pub = self.create_publisher(Bool, '/g1/obstacle_active', 10)
        self.obstacle_pose_pub = self.create_publisher(PoseStamped, '/g1/obstacle_pose', 10)
        self.clearance_pub = self.create_publisher(Float32MultiArray, '/g1_sim/clearance', 10)
        self.pace_pub = self.create_publisher(Float32, '/g1_sim/realtime_ratio', 10)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_command, 10)
        self.create_subscription(Bool, '/g1/nav_enable', lambda m: setattr(self, 'nav_enabled', m.data), 10)
        self.create_service(Trigger, '/g1/release', self.accept)
        self.create_service(SetBool, '/g1/obstacle', self.set_obstacle)

    def on_goal_status(self, message):
        if self.cast and self.cast.started is None and any(status.status in (1, 2) for status in message.status_list):
            self.cast.start(self.time)
            self.get_logger().info('First goal received: the people set off')

    def start_actors(self, request, response):
        if self.cast:
            self.cast.start(self.time)
        response.success = True
        return response

    def accept(self, request, response):
        response.success = True
        return response

    def set_obstacle(self, request, response):
        self.obstacle_active = bool(request.data)
        response.success = True
        return response

    def on_command(self, message):
        command = np.array([message.linear.x, message.linear.y, message.angular.z])
        if np.all(np.isfinite(command)):
            self.command = np.clip(command, LIMITS[:, 0], LIMITS[:, 1])
            self.command_time = self.time

    def obstacles(self):
        extra = [self.obstacle] if self.obstacle_active else []
        if self.cast:
            extra.extend(self.cast.rectangles(self.time))
        return np.vstack([self.rectangles, *extra]) if extra else self.rectangles

    def visible(self, x, y):
        """Can the lidar see the point: within range and no wall in between."""
        offset = np.array([x, y]) - self.pose[:2]
        distance = float(np.linalg.norm(offset))
        if distance > LIDAR_RANGE or distance < 1e-6:
            return distance <= LIDAR_RANGE
        walls = self.rectangles[self.rectangles[:, 4] >= SEE_OVER]
        return bool(ray_hits(self.pose[:2], (offset / distance)[None], walls).min(initial=np.inf) > distance)

    def gap(self, position, rectangles):
        """Distance from the body's edge to the nearest rectangle; negative when overlapping."""
        offset = np.abs(position - rectangles[:, :2]) - rectangles[:, 2:4]
        outside = np.linalg.norm(np.maximum(offset, 0.), axis=1)
        inside = np.minimum(offset.max(axis=1), 0.)
        nearest = float((outside + inside).min())
        # People and tables are round. `rectangles` holds their bounding squares (the lidar
        # rays use those); for the body, measure to the disc, or the robot would be said to
        # touch a corner that is not there.
        if self.cast:
            movers = len(self.cast.movers)
            plain = np.ones(len(rectangles), dtype=bool)
            for index, mover in enumerate(self.cast.movers):
                plain[len(rectangles) - movers + index] = not mover.round
            nearest = float((outside + inside)[plain].min())
            for x, y, radius in self.cast.discs(self.time):
                nearest = min(nearest, float(np.hypot(position[0] - x, position[1] - y) - radius))
        return nearest - BODY_RADIUS

    def move(self):
        fresh = self.nav_enabled and self.time - self.command_time < .3
        target = self.command * GAIN if fresh and np.linalg.norm(self.command) >= .02 else np.zeros(3)
        self.velocity += np.clip(target - self.velocity, -ACCELERATION * STEP, ACCELERATION * STEP)
        yaw = self.pose[2]
        step = np.array([math.cos(yaw) * self.velocity[0] - math.sin(yaw) * self.velocity[1],
                         math.sin(yaw) * self.velocity[0] + math.cos(yaw) * self.velocity[1]]) * STEP
        rectangles = self.obstacles()
        if self.gap(self.pose[:2] + step, rectangles) < 0:
            # Walking into something: the body stops there. Count it as a contact.
            self.contacts += 1
            self.velocity[:2] = 0.
        else:
            self.pose[:2] += step
        self.pose[2] += self.velocity[2] * STEP

    def scan(self):
        """Points in the robot's frame where the lidar would see walls and obstacles."""
        rectangles = self.obstacles()
        angles = self.ray_angles + self.pose[2]
        directions = np.column_stack([np.cos(angles), np.sin(angles)])
        distance = ray_hits(self.pose[:2], directions, rectangles)
        tall = rectangles[:, 4] >= SEE_OVER
        points = []
        # A wall hides what is behind it; a low panel does not, the lidar looks over it.
        for mask, height in ((tall, 1.2), (~tall, 0.5)):
            if mask.any():
                nearest = distance[:, mask].min(axis=1)
                seen = nearest < LIDAR_RANGE
                local = np.column_stack([np.cos(self.ray_angles[seen]), np.sin(self.ray_angles[seen])]) * nearest[seen, None]
                points.append(np.column_stack([local, np.full(seen.sum(), height), np.ones(seen.sum())]))
        return np.concatenate(points).astype('<f4') if points else np.zeros((0, 4), '<f4')

    def publish(self, stamp, scan_due):
        x, y, yaw = scene_map.to_map(self.origin, *self.pose)
        if self.noise:
            x, y = x + self.random.normal(0, self.noise), y + self.random.normal(0, self.noise)
        half = yaw / 2
        for parent, child, tx, ty, rz, rw in (('map', 'odom', 0., 0., 0., 1.),
                                              ('odom', 'base_footprint', x, y, math.sin(half), math.cos(half))):
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id, transform.child_frame_id = stamp, parent, child
            transform.transform.translation.x, transform.transform.translation.y = tx, ty
            transform.transform.rotation.z, transform.transform.rotation.w = rz, rw
            self.tf.sendTransform(transform)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = math.sin(half), math.cos(half)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, self.velocity)
        self.odom_pub.publish(odom)
        if not scan_due:
            return
        truth = PoseStamped()
        truth.header.stamp, truth.header.frame_id = stamp, 'map'
        truth.pose.position.x, truth.pose.position.y, truth.pose.position.z = float(self.pose[0]), float(self.pose[1]), .78
        truth.pose.orientation.z, truth.pose.orientation.w = math.sin(self.pose[2] / 2), math.cos(self.pose[2] / 2)
        self.truth_pub.publish(truth)
        packed = self.scan()
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, 'base_footprint'
        cloud.height, cloud.width = 1, len(packed)
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=7, count=1)
                        for i, name in enumerate(['x', 'y', 'z', 'intensity'])]
        cloud.point_step, cloud.row_step, cloud.is_dense = 16, 16 * len(packed), True
        cloud.data = array.array('B', packed.tobytes())
        self.cloud_pub.publish(cloud)
        self.confidence_pub.publish(Float32(data=.95))
        self.released_pub.publish(Bool(data=True))
        self.ready_pub.publish(Bool(data=self.nav_enabled))
        self.obstacle_pub.publish(Bool(data=self.obstacle_active))
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, 'map'
        pose.pose.position.x, pose.pose.position.y = float(self.obstacle[0]), float(self.obstacle[1])
        pose.pose.position.z = .75 if self.obstacle_active else -5.
        self.obstacle_pose_pub.publish(pose)
        if self.cast:
            everyone = self.cast.markers(self.time, stamp)
            self.objects_pub.publish(everyone)
            seen = MarkerArray()
            seen.markers = [marker for marker, (x, y) in zip(everyone.markers, self.cast.positions(self.time))
                            if self.visible(x, y)]
            self.detected_pub.publish(seen)
        self.clearance_pub.publish(Float32MultiArray(
            data=[self.gap(self.pose[:2], self.obstacles()), float(self.contacts),
                  self.cast.waited() if self.cast else 0.,
                  min([float(np.hypot(x - self.pose[0], y - self.pose[1]) - radius - BODY_RADIUS)
                       for x, y, radius in (self.cast.discs(self.time, 'person') if self.cast else [])], default=100.)]))
        tmp = self.status_path.with_name(self.status_path.name + f'.tmp-{os.getpid()}')
        tmp.write_text(f'{time.time():.6f} 3\n')
        tmp.replace(self.status_path)

    def run(self):
        start = time.monotonic()
        pace_wall, pace_time = start, 0.
        tick = 0
        while rclpy.ok():
            self.move()
            self.time += STEP
            if self.cast:
                self.cast.advance(self.time, self.pose[:2])
            tick += 1
            stamp = rclpy.time.Time(nanoseconds=round(self.time * 1e9)).to_msg()
            clock = Clock()
            clock.clock = stamp
            self.clock_pub.publish(clock)
            self.publish(stamp, scan_due=tick % 5 == 0)
            rclpy.spin_once(self, timeout_sec=0.)
            now = time.monotonic()
            if now - pace_wall >= 1.:
                # Share of the requested pace that was kept; below 1 the machine cannot keep up.
                self.pace_pub.publish(Float32(data=float((self.time - pace_time) / (now - pace_wall) / self.rate)))
                pace_wall, pace_time = now, self.time
            time.sleep(max(0., start + self.time / self.rate - time.monotonic()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', default='room', choices=list(scenes.SCENES))
    parser.add_argument('--map-dir', required=True, type=Path)
    parser.add_argument('--start-x', type=float)
    parser.add_argument('--start-y', type=float)
    parser.add_argument('--start-yaw', type=float)
    parser.add_argument('--actors', help='Name of a cast of people and boxes defined by the scene')
    parser.add_argument('--rate', type=float, default=1., help='Simulated seconds per real second')
    parser.add_argument('--noise', type=float, default=.01, help='Standard deviation of the reported position (m)')
    args = parser.parse_args()
    scene = scenes.load(args.scene)
    if args.actors and args.actors not in scene.actors:
        parser.error(f'scene {args.scene} has casts: {", ".join(scene.actors) or "none"}')
    start = [value if value is not None else default
             for value, default in zip((args.start_x, args.start_y, args.start_yaw), scene.start)]
    rclpy.init(args=[])
    node = LiteSim(scene, args.map_dir, start, args.rate, args.noise, args.actors)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
