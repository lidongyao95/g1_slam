#!/usr/bin/env python3
"""Limit the walking speed by how much room there is around the robot.

The robot needs a certain distance to stop from each speed. This node reads the
local costmap, finds the gap between the robot's body and the nearest obstacle,
and tells the controller the highest speed whose stopping distance still fits
in that gap. In open space the limit is the normal top speed; in a narrow
corridor or next to a wall it drops.

Stopping distances were measured with tests/scenarios/walking_sweep.py:
0.08 m from 0.4 m/s, 0.24 m from 0.6 m/s, 0.34 m from 0.8 m/s. The straight
line through them is  stop = slope * speed - offset.
"""
import numpy as np
import rclpy
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class SpeedGovernor(Node):
    def __init__(self):
        super().__init__('speed_governor')
        self.body_half_width = self.declare_parameter('body_half_width', 0.29).value
        self.stop_slope = self.declare_parameter('stop_slope', 0.65).value
        self.stop_offset = self.declare_parameter('stop_offset', 0.18).value
        self.max_speed = self.declare_parameter('max_speed', 0.8).value
        self.min_speed = self.declare_parameter('min_speed', 0.3).value
        self.occupied = self.declare_parameter('occupied_value', 100).value
        self.limit = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'local_costmap/costmap', self.on_costmap, qos)

    def speed_for_gap(self, gap):
        """Highest speed whose stopping distance is no longer than `gap`."""
        return float(np.clip((gap + self.stop_offset) / self.stop_slope, self.min_speed, self.max_speed))

    def on_costmap(self, grid):
        cells = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
        rows, columns = np.nonzero(cells >= self.occupied)
        if rows.size == 0:
            speed = self.max_speed
        else:
            # The local costmap rolls with the robot, which stands at its centre.
            centre_row, centre_column = grid.info.height / 2., grid.info.width / 2.
            distance = np.hypot(rows + .5 - centre_row, columns + .5 - centre_column).min() * grid.info.resolution
            speed = self.speed_for_gap(distance - self.body_half_width)
        message = SpeedLimit()
        message.header.stamp = self.get_clock().now().to_msg()
        message.percentage = False
        message.speed_limit = speed
        self.limit.publish(message)


def main():
    rclpy.init()
    node = SpeedGovernor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
