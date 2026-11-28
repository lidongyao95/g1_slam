#!/usr/bin/env python3
"""Keep the robot off walls: a reflex between the controller and the legs.

Every velocity command passes through this node. For each obstacle that is
close to the body in the local costmap it

  - takes away the part of the command that heads for that obstacle, and
  - adds a small velocity straight away from it (the robot can step sideways).

The pushes from all nearby obstacles are added as vectors. One wall pushes the
robot straight away from itself. Walls on opposite sides push against each
other, so in a narrow place the robot is steered to the middle without the
node knowing anything about corridors. Turning is left alone: measured while
walking, the body reaches about the same distance in every direction, so
turning does not bring any part of it closer to a wall.

It also notices when the robot is told to move but does not, which is how a
robot without bumpers finds out it is leaning on something, and backs off the
way it came for a moment.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

SECTORS = 16


class ProximityGuard(Node):
    def __init__(self):
        super().__init__('proximity_guard')
        declare = lambda name, value: self.declare_parameter(name, value).value
        self.half_width = declare('body_half_width', 0.32)   # half the width the walking robot covers (m)
        self.safe_gap = declare('safe_gap', 0.15)            # start reacting below this gap (m)
        self.stop_gap = declare('stop_gap', 0.05)            # no approach at all below this gap (m)
        self.push_speed = declare('push_speed', 0.2)         # largest speed added to step away (m/s)
        self.stuck_seconds = declare('stuck_seconds', 1.0)   # commanded but not moving for this long = stuck
        self.retreat_seconds = declare('retreat_seconds', 1.0)
        self.base_frame = declare('robot_base_frame', 'base_footprint')
        self.grid = None
        self.speed = 0.
        self.stuck_since = None
        self.retreat_until = None
        self.retreat = Twist()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.output = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.status = self.create_publisher(String, '/g1/guard_status', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'local_costmap/costmap', self.on_grid, latched)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Twist, 'cmd_vel_raw', self.on_command, 10)

    def on_grid(self, grid):
        cells = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
        rows, columns = np.nonzero(cells >= 100)
        origin = grid.info.origin.position
        self.grid = (grid.header.frame_id,
                     origin.x + (columns + .5) * grid.info.resolution,
                     origin.y + (rows + .5) * grid.info.resolution)

    def on_odom(self, odom):
        twist = odom.twist.twist
        self.speed = math.hypot(twist.linear.x, twist.linear.y) + abs(twist.angular.z) * .3

    def nearest_by_sector(self):
        """Gap to the nearest obstacle in each direction around the robot, in its own frame."""
        if self.grid is None:
            return None
        frame, xs, ys = self.grid
        try:
            transform = self.buffer.lookup_transform(frame, self.base_frame, Time())
        except TransformException:
            return None
        t, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = xs - t.x, ys - t.y
        distance = np.hypot(dx, dy)
        near = distance < self.half_width + self.safe_gap + .1
        if not near.any():
            return []
        bearing = np.arctan2(dy[near], dx[near]) - yaw
        sector = np.floor((bearing % (2 * math.pi)) / (2 * math.pi / SECTORS)).astype(int)
        found = []
        for index in np.unique(sector):
            members = sector == index
            closest = np.argmin(distance[near][members])
            found.append((float(distance[near][members][closest] - self.half_width),
                          float(bearing[members][closest])))
        return found

    def on_command(self, command):
        now = self.get_clock().now().nanoseconds * 1e-9
        obstacles = self.nearest_by_sector()
        vx, vy, wz = command.linear.x, command.linear.y, command.angular.z
        note = ''
        if obstacles:
            push_x = push_y = 0.
            strongest = 0.
            for gap, bearing in obstacles:
                if gap >= self.safe_gap:
                    continue
                # 0 at safe_gap, 1 at stop_gap and closer.
                weight = min(1., (self.safe_gap - gap) / (self.safe_gap - self.stop_gap))
                ux, uy = math.cos(bearing), math.sin(bearing)
                towards = max(0., vx * ux + vy * uy)
                vx -= weight * towards * ux
                vy -= weight * towards * uy
                push_x -= weight * ux
                push_y -= weight * uy
                strongest = max(strongest, weight)
            if strongest > 0:
                size = math.hypot(push_x, push_y)
                if size > 1e-6:
                    scale = self.push_speed * min(1., size) / size
                    vx += push_x * scale
                    vy += push_y * scale
                note = 'keeping off an obstacle'
        # Told to move but standing still: the body is against something. Back off the way it came.
        asked = math.hypot(command.linear.x, command.linear.y)
        if self.retreat_until is not None and now < self.retreat_until:
            vx, vy, wz = self.retreat.linear.x, self.retreat.linear.y, 0.
            note = 'stuck; backing off'
        elif asked > .15 and self.speed < .03:
            if self.stuck_since is None:
                self.stuck_since = now
            elif now - self.stuck_since > self.stuck_seconds:
                self.retreat.linear.x = -self.push_speed * command.linear.x / asked
                self.retreat.linear.y = -self.push_speed * command.linear.y / asked
                self.retreat_until = now + self.retreat_seconds
                self.stuck_since = None
        else:
            self.stuck_since = None
        out = Twist()
        out.linear.x, out.linear.y, out.angular.z = vx, vy, wz
        self.output.publish(out)
        if note:
            self.status.publish(String(data=note))


def main():
    rclpy.init()
    node = ProximityGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
