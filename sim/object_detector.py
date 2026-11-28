#!/usr/bin/env python3
"""Tell what the things are that the lidar sees and the map does not have.

Used in the simulation only; the real robot does not need to recognise people.

Each lidar cloud is put into the map frame. Points on the floor, above head height
or on something the map already shows are dropped. What is left is grouped into
objects, and each object is named from its shape:

  person   narrow and tall, or anything that has moved
  panel    thin and long
  table    round when seen from above, table height
  box      anything else of furniture size
  unknown  too big or too odd to name; treated like a box by the behavior tree

The result goes out on /g1/objects, which is what the behavior tree reads.

Two things make up for what one scan cannot show:

  - The clouds of the last second are used together. A single scan puts only a
    handful of points on a person eight metres away and one line across a table top.
  - Objects are remembered for a while after they drop out of view, and their
    outlines are published as points on /g1/object_cloud for the costmaps. The lidar
    sits high and cannot see a low object right beside the robot; without this the
    costmap forgets a table just as the robot reaches it.
"""
import argparse
import array
import json
import math
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError

CELL = 0.08          # grid used to group points into objects (m)
MAP_MARGIN = 0.15    # points this close to a wall on the map belong to the wall (m)
WINDOW = 1.0         # seconds of lidar clouds used together
MEMORY = 15.0        # seconds an object is remembered after it was last seen


def measure(xy, height):
    """Length, width, height and roundness of one object from its points.

    Length and width are the sides of the smallest rectangle that holds the object's
    outline, whichever way the object is turned. Roundness is the area of the outline
    divided by the area of that rectangle: about 0.79 for a disc and 1.0 for a rectangle.
    """
    centre = xy.mean(axis=0)
    length, width, fill = float(np.ptp(xy, axis=0).max()), 0.0, 1.0
    try:
        hull = ConvexHull(xy)
        outline = xy[hull.vertices]
        best = None
        # The smallest enclosing rectangle has one side along an edge of the outline.
        for edge in np.diff(np.vstack([outline, outline[:1]]), axis=0):
            size = np.hypot(*edge)
            if size < 1e-9:
                continue
            ux, uy = edge / size
            extent = np.ptp(outline @ np.array([[ux, -uy], [uy, ux]]), axis=0)
            if best is None or extent[0] * extent[1] < best[0] * best[1]:
                best = extent
        length, width = sorted(map(float, best), reverse=True)
        fill = float(hull.volume / max(length * width, 1e-6))
    except (QhullError, TypeError, ValueError):
        pass          # too few points, or all in a line: keep the plain extent
    return dict(centre=centre, length=length, width=width,
                height=float(np.percentile(height, 95)), fill=fill)


def classify(shape, moved=False):
    """Name an object from its measured shape. Sizes in metres."""
    length, width, height, fill = shape['length'], shape['width'], shape['height'], shape['fill']
    if moved:
        return 'person'
    if width <= 0.15 and length >= 0.5:
        return 'panel'
    if length <= 0.65 and height >= 1.3:
        return 'person'
    if length > 1.6:
        return 'unknown'
    if 0.6 <= length <= 1.3 and width >= 0.7 * length and fill < 0.89 and 0.5 <= height <= 1.0:
        return 'table'
    return 'box'


def group(xy, height):
    """Split points into objects: points in touching grid cells belong together."""
    if len(xy) == 0:
        return []
    cells = np.floor((xy - xy.min(axis=0)) / CELL).astype(int)
    grid = np.zeros(cells.max(axis=0) + 1, dtype=bool)
    grid[cells[:, 0], cells[:, 1]] = True
    labels, count = ndimage.label(grid, structure=np.ones((3, 3)))
    membership = labels[cells[:, 0], cells[:, 1]]
    objects = []
    for label in range(1, count + 1):
        members = membership == label
        if members.sum() >= 6:
            objects.append((xy[members], height[members]))
    return objects


class StaticMap:
    """The saved map, used to ignore points that belong to walls and furniture on it."""

    def __init__(self, map_dir):
        map_dir = Path(map_dir)
        info = yaml.safe_load((map_dir / 'map.yaml').read_text())
        with open(map_dir / info['image'], 'rb') as stream:
            assert stream.readline().strip() == b'P5'
            width, rows = map(int, stream.readline().split())
            stream.readline()
            image = np.frombuffer(stream.read(), dtype=np.uint8).reshape(rows, width)[::-1]
        self.resolution = info['resolution']
        self.origin = np.array(info['origin'][:2])
        reach = int(math.ceil(MAP_MARGIN / self.resolution))
        self.occupied = ndimage.binary_dilation(image == 0, iterations=reach)
        self.floor = float(json.loads((map_dir / 'metadata.json').read_text())['floor_z'])

    def new_points(self, xyz):
        """Points between ankle and head height that the map does not explain."""
        height = xyz[:, 2] - self.floor
        keep = (height > 0.15) & (height < 1.9)
        cells = np.floor((xyz[:, :2] - self.origin) / self.resolution).astype(int)
        inside = (cells[:, 0] >= 0) & (cells[:, 1] >= 0) & \
                 (cells[:, 0] < self.occupied.shape[1]) & (cells[:, 1] < self.occupied.shape[0])
        keep &= inside
        keep[keep] &= ~self.occupied[cells[keep, 1], cells[keep, 0]]
        return xyz[keep, :2], height[keep]


class Tracks:
    """Remembers each object: where it was first seen, where it is now and how big it is.

    An object that has travelled is a person. One that is out of view is kept for a
    while, so the costmap does not lose it when the robot comes too close to see it.
    """

    def __init__(self):
        self.items = {}
        self.next_id = 0

    def update(self, shape, now):
        """Match a seen object to a remembered one; returns its id and whether it has travelled."""
        centre = shape['centre']
        best, distance = None, 0.5
        for key, item in self.items.items():
            d = float(np.hypot(*(centre - item['centre'])))
            if d < distance:
                best, distance = key, d
        if best is None:
            best = self.next_id
            self.next_id += 1
            self.items[best] = dict(first=centre, kind=None)
        item = self.items[best]
        # A partly seen object's centre shifts as the robot walks round it, so only a clear
        # journey by something person-sized counts as walking.
        moved = float(np.hypot(*(centre - item['first']))) > 0.7 and shape['length'] <= 0.9
        item.update(centre=centre, seen=now, length=shape['length'], width=shape['width'],
                    height=shape['height'], moved=moved)
        return best, moved

    def forget(self, now):
        # A person may walk off while unseen; do not keep a place for them for long.
        self.items = {key: item for key, item in self.items.items()
                      if now - item['seen'] < (2. if item.get('kind') == 'person' else MEMORY)}

    def outline_points(self, floor):
        """Points filling each remembered object's footprint, for the costmaps."""
        points = []
        for item in self.items.values():
            radius = max(item['length'], item['width']) / 2
            steps = np.arange(-radius, radius + 1e-6, 0.05)
            gx, gy = np.meshgrid(steps, steps)
            inside = np.hypot(gx, gy) <= radius + 0.02
            if item['width'] <= 0.15:        # a panel: its direction is not kept, so mark its centre line sparsely
                inside &= np.abs(gy) < 0.03
            points.append(np.column_stack([item['centre'][0] + gx[inside], item['centre'][1] + gy[inside],
                                           np.full(inside.sum(), floor + 0.5)]))
        return np.concatenate(points) if points else np.zeros((0, 3))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from tf2_ros import Buffer, TransformException, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', required=True)
    args = parser.parse_args()
    static = StaticMap(args.map_dir)
    rclpy.init(args=[])
    node = Node('g1_object_detector', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)      # noqa: F841 (keeps the subscription alive)
    publisher = node.create_publisher(MarkerArray, '/g1/objects', 10)
    cloud_publisher = node.create_publisher(PointCloud2, '/g1/object_cloud', 10)
    tracks = Tracks()
    recent = []          # (time, points in the map frame) of the last WINDOW seconds
    state = {'last': 0.}

    def on_cloud(cloud):
        now = node.get_clock().now().nanoseconds * 1e-9
        try:
            transform = buffer.lookup_transform('map', cloud.header.frame_id, Time())
        except TransformException:
            return
        points = np.frombuffer(cloud.data, dtype=np.float32).reshape(-1, cloud.point_step // 4)[:, :3]
        q, t = transform.transform.rotation, transform.transform.translation
        rotation = np.array([
            [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]])
        recent.append((now, points.astype(np.float64) @ rotation.T + np.array([t.x, t.y, t.z])))
        while recent and (now - recent[0][0] > WINDOW or recent[0][0] > now):
            recent.pop(0)
        if now - state['last'] < 0.19:       # name things five times a second
            return
        state['last'] = now
        message = MarkerArray()
        for xy, height in group(*static.new_points(np.concatenate([cloud_points for _, cloud_points in recent]))):
            shape = measure(xy, height)
            key, moved = tracks.update(shape, now)
            kind = classify(shape, moved)
            tracks.items[key]['kind'] = kind
            marker = Marker()
            marker.header.stamp, marker.header.frame_id = cloud.header.stamp, 'map'
            marker.ns, marker.id = kind, key
            marker.type, marker.action = Marker.CYLINDER, Marker.ADD
            marker.pose.position.x, marker.pose.position.y = map(float, shape['centre'])
            marker.pose.position.z = static.floor + shape['height'] / 2
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y, marker.scale.z = shape['length'], max(shape['width'], .05), shape['height']
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .2, .8, .6
            marker.lifetime.nanosec = 500_000_000
            message.markers.append(marker)
        tracks.forget(now)
        publisher.publish(message)
        remembered = tracks.outline_points(static.floor).astype('<f4')
        outline = PointCloud2()
        outline.header.stamp, outline.header.frame_id = cloud.header.stamp, 'map'
        outline.height, outline.width = 1, len(remembered)
        outline.fields = [PointField(name=name, offset=4 * i, datatype=7, count=1) for i, name in enumerate('xyz')]
        outline.point_step, outline.row_step, outline.is_dense = 12, 12 * len(remembered), True
        outline.data = array.array('B', remembered.tobytes())
        cloud_publisher.publish(outline)

    node.create_subscription(PointCloud2, '/cloud_registered_body_1', on_cloud, 5)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
