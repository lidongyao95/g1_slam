#!/usr/bin/env python3
"""Tell what the things are that the lidar sees and the map does not have.

Used in the simulation only; the real robot does not need to recognise people.

Each lidar cloud is put into the map frame. Points on the floor, above head height
or on something the map already shows are dropped. What is left is grouped into
objects, and each object is named from its shape:

  person   narrow and tall, or anything that has walked off
  panel    thin and long
  table    round when seen from above, table height
  box      anything else of furniture size
  unknown  too big or too odd to name; treated like a box by the behavior tree

The result goes out on /g1/objects, which is what the behavior tree reads.

Four things make up for what one scan cannot show:

  - The clouds of the last second are used together. A single scan puts only a
    handful of points on a person eight metres away and one line across a table top.
  - Each object keeps everything that has been seen of it while it stood still, so its
    outline fills in as the robot walks past and sees more sides.
  - With --predict SECONDS, the places a walking person will reach in that time are marked
    for the costmaps too. Off by default: with someone crossing the corridor again and
    again it did not keep the robot farther from them (0.07-0.10 m either way, five runs
    each) and the runs took longer (median 54 s against 39 s), because the robot waited more.
  - Objects are remembered for a while after they drop out of view, and their
    outlines are published as points on /g1/object_cloud for the costmaps. The lidar
    sits high and cannot see a low object right beside the robot; without this the
    costmap forgets a table just as the robot reaches it.
"""
import argparse
import array
import json
import math
import os
from pathlib import Path

import numpy as np
import yaml
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError

CELL = 0.08          # grid used to group points into objects (m)
MAP_MARGIN = 0.12    # points this close to a wall on the map belong to the wall (m) ...
MARGIN_PER_METRE = 0.01   # ... plus this much per metre from the lidar: a small error in
                          # heading moves a far point more
RESTLESS = 0.03      # --person-by motion only: an object whose middle wanders this much while the
                     # robot stands is taken to be alive (m). A standing person in the simulation
                     # sways 0.05; a box 3 m away measured 0.011-0.017, a table 0.004-0.008. It
                     # is not reliable: at 4 m in a doorway, boxes, tables and panels wandered
                     # past the threshold too and were called people in half the runs or more.
STALE = 2.0          # a part of an object not seen for this long is "where it used to be" (s)
SIGHT = 5.0          # objects are only looked for this close to the lidar (m): farther off
                     # there are too few points on them to name them or to see them shift.
                     # The global costmap marks new obstacles up to 4.5 m for the same reason.
PATCH = 0.04         # size of the cells in which an object's seen surface is kept (m)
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


def classify(shape, moved=False, person_by='both'):
    """Name an object from its measured shape. Sizes in metres.

    `person_by` says what makes a person: 'shape', 'motion' or 'both'.
    """
    length, width, height, fill = shape['length'], shape['width'], shape['height'], shape['fill']
    if moved and person_by != 'shape':
        return 'person'
    if person_by == 'motion' and length <= 0.65 and height >= 1.3:
        return 'unknown'         # looks like a person, but has not moved yet
    if width <= 0.15 and length >= 0.5:
        return 'panel'
    if length <= 0.65 and height >= 1.3:
        return 'person'
    if length > 1.6:
        return 'unknown'
    if 0.6 <= length <= 1.3 and width >= 0.7 * length and 0.70 <= fill < 0.89 and 0.5 <= height <= 1.0:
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
        # Distance from every cell to the nearest wall cell on the map, in metres.
        self.to_wall = ndimage.distance_transform_edt(image != 0) * self.resolution
        self.floor = float(json.loads((map_dir / 'metadata.json').read_text())['floor_z'])

    def new_points(self, xyz, sensor=None):
        """Points between ankle and head height that the map does not explain.

        `sensor` is the lidar's position; farther points need to be farther from a wall
        to count, because a small error in heading shifts them more.
        """
        height = xyz[:, 2] - self.floor
        keep = (height > 0.15) & (height < 1.9)
        cells = np.floor((xyz[:, :2] - self.origin) / self.resolution).astype(int)
        keep &= (cells[:, 0] >= 0) & (cells[:, 1] >= 0) & \
                (cells[:, 0] < self.to_wall.shape[1]) & (cells[:, 1] < self.to_wall.shape[0])
        margin = np.full(len(xyz), MAP_MARGIN)
        if sensor is not None:
            keep &= np.hypot(xyz[:, 0] - sensor[0], xyz[:, 1] - sensor[1]) < SIGHT
            margin += MARGIN_PER_METRE * np.hypot(xyz[:, 0] - sensor[0], xyz[:, 1] - sensor[1])
        keep[keep] &= self.to_wall[cells[keep, 1], cells[keep, 0]] > margin[keep]
        return xyz[keep, :2], height[keep]


class Tracks:
    """Remembers each object: the surface seen of it so far, and whether it has walked.

    The surface is kept as small cells, each with the time it was last seen. While an
    object stands still, every new view adds to it, so the shape is measured from all
    sides seen so far. If what is seen now lies clear of every part that has not been
    seen for a while, the object is no longer where it was: it walks, so it is a person,
    and only its fresh surface counts from then on. An object out of view is kept for a
    while, so the costmap does not lose it when the robot comes too close to see it.
    """

    def __init__(self):
        self.items = {}
        self.next_id = 0

    @staticmethod
    def centres(cells):
        return (np.array(list(cells)) + .5) * PATCH

    def update(self, xy, height, now):
        """Add one seen object. Returns its id, its shape from all views, and whether it walked."""
        view = {}
        for cell, h in zip(map(tuple, np.floor(xy / PATCH).astype(int)), height):
            view[cell] = max(h, view.get(cell, 0.))
        seen = self.centres(view)
        # It is the remembered object whose surface it touches or nearly touches.
        best, distance = None, 0.3
        for key, item in self.items.items():
            known = self.centres(item['surface'])
            if np.abs(known.mean(axis=0) - seen.mean(axis=0)).max() > 3.:
                continue
            gap = float(np.hypot(*(known[:, None] - seen[None]).transpose(2, 0, 1)).min())
            if gap < distance:
                best, distance = key, gap
        if best is None:
            best = self.next_id
            self.next_id += 1
            self.items[best] = dict(surface={}, walked=False, away=0)
        item = self.items[best]
        stale = [cell for cell, (_, last) in item['surface'].items() if now - last > STALE]
        if stale and not item['walked']:
            old = self.centres(stale)
            gap = float(np.hypot(*(old[:, None] - seen[None]).transpose(2, 0, 1)).min())
            # 0.4 m for a full second. With 0.25 m for 0.6 s a round table in a doorway was once
            # taken for a walker: the door frame hides a different part of it as the robot comes
            # nearer, and the part seen now lay clear of the part seen before.
            item['away'] = item['away'] + 1 if gap > 0.4 else 0
            item['walked'] = item['away'] >= 5
        if item['walked']:
            for cell in stale:
                del item['surface'][cell]
        for cell, h in view.items():
            item['surface'][cell] = (max(h, item['surface'].get(cell, (0., 0.))[0]), now)
        shape = measure(self.centres(item['surface']), np.array([h for h, _ in item['surface'].values()]))
        item.update(seen=now, shape=shape)
        return best, shape, item['walked']

    def restlessness(self, key, fresh, now):
        """How much the object's middle has wandered over the last few seconds (m), or None.

        `fresh` holds the points of the last third of a second. A box does not move at
        all; a person standing in one place still shifts about.
        """
        item = self.items[key]
        centre, reach = item['shape']['centre'], item['shape']['length'] / 2 + 0.15
        mine = fresh[np.hypot(fresh[:, 0] - centre[0], fresh[:, 1] - centre[1]) < reach] if len(fresh) else fresh
        trail = [entry for entry in item.get('trail', []) if now - entry[0] < 4.]
        if len(mine) >= 4:
            trail.append((now, *mine.mean(axis=0)))
        item['trail'] = trail
        if len(trail) < 10 or trail[-1][0] - trail[0][0] < 2.5:
            return None
        places = np.array(trail)[:, 1:]
        return float(np.sqrt(places.var(axis=0).sum()))

    def alive(self, key, restless):
        """Note whether the object was restless this time; True once it has been three times running."""
        item = self.items[key]
        item['restless'] = item.get('restless', 0) + 1 if restless else 0
        if item['restless'] >= 3:
            item['walked'] = True
        return item['walked']

    def forget(self, now, sensor=None):
        """Drop what is no longer there.

        A person may walk off while unseen, so their place is kept for two seconds only.
        Other things are remembered while the lidar cannot see their place: right beside
        the robot (too low for it) or beyond its sight. A place the lidar does look at and
        finds empty is forgotten after a second and a half; otherwise something that has
        left would keep blocking the way on the costmap.
        """
        def keep(item):
            unseen = now - item['seen']
            if item.get('kind') == 'person':
                return unseen < 2.
            if sensor is not None and unseen > 1.5:
                away = float(np.hypot(*(item['shape']['centre'] - sensor)))
                if 1.2 < away < SIGHT - 0.5:
                    return False
            return unseen < MEMORY
        self.items = {key: item for key, item in self.items.items() if keep(item)}

    def velocity(self, key, now):
        """Speed of a walking object along x and y (m/s), from where it was seen over the last second."""
        item = self.items[key]
        recent = [entry for entry in item.get('trail', []) if now - entry[0] < 1.2]
        item['velocity'] = (0., 0.)
        if item['walked'] and len(recent) >= 4 and recent[-1][0] - recent[0][0] >= 0.6:
            span = recent[-1][0] - recent[0][0]
            vx, vy = (recent[-1][1] - recent[0][1]) / span, (recent[-1][2] - recent[0][2]) / span
            if 0.2 < math.hypot(vx, vy) < 2.:
                item['velocity'] = (vx, vy)
        return item['velocity']

    def outline_points(self, floor, now=0., predict=0., robot=None):
        """Points for the costmaps: the remembered surface of every object, and for one
        that is walking, where it will be over the next `predict` seconds if it keeps going."""
        points = []
        for item in self.items.values():
            cells = item['surface']
            if item['walked']:      # where it is now, not the trail it left
                cells = [cell for cell, (_, last) in cells.items() if now - last < 0.5]
            if not cells:
                continue
            here = self.centres(cells)
            points.append(here)
            vx, vy = item.get('velocity', (0., 0.))
            if predict and (vx or vy):
                for ahead in np.arange(0.4, predict + 1e-6, 0.4):
                    there = here + [vx * ahead, vy * ahead]
                    # Not on top of the robot: it cannot plan a way out of a place marked as taken.
                    if robot is None or np.hypot(*(there.mean(axis=0) - robot)) > 0.8:
                        points.append(there)
        if not points:
            return np.zeros((0, 3))
        points = np.concatenate(points)
        return np.column_stack([points, np.full(len(points), floor + 0.5)])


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
    parser.add_argument('--person-by', choices=('shape', 'motion', 'both'),
                        default=os.environ.get('G1_DETECTOR_PERSON', 'both'),
                        help="what makes a person: its shape, having moved, or either. 'motion' also "
                             'counts shifting about on the spot (experimental)')
    parser.add_argument('--predict', type=float, default=float(os.environ.get('G1_DETECTOR_PREDICT', '0')),
                        help='also mark where a walking person will be this many seconds ahead (experimental; off by default)')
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
    walk = []            # (time, x, y) of the lidar over the last four seconds
    waiting = []         # clouds whose pose at the time of the scan is not known yet
    state = {'last': 0.}

    def on_cloud(latest):
        # Each cloud is placed with the robot's pose at the moment of the scan. The latest
        # pose would be wrong by several degrees while the robot turns, and at eight metres
        # that moves a wall by more than half a metre.
        waiting.append(latest)
        del waiting[:-10]
        while waiting:
            try:
                transform = buffer.lookup_transform('map', waiting[0].header.frame_id,
                                                    Time.from_msg(waiting[0].header.stamp))
            except TransformException:
                return
            place(waiting.pop(0), transform)

    def place(cloud, transform):
        now = Time.from_msg(cloud.header.stamp).nanoseconds * 1e-9
        points = np.frombuffer(cloud.data, dtype=np.float32).reshape(-1, cloud.point_step // 4)[:, :3]
        q, t = transform.transform.rotation, transform.transform.translation
        rotation = np.array([
            [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)]])
        xyz = points.astype(np.float64) @ rotation.T + np.array([t.x, t.y, t.z])
        recent.append((now, *static.new_points(xyz, sensor=(t.x, t.y))))
        while recent and (now - recent[0][0] > WINDOW or recent[0][0] > now):
            recent.pop(0)
        if now - state['last'] < 0.19:       # name things five times a second
            return
        state['last'] = now
        message = MarkerArray()
        # Has the robot stood in one place for the last four seconds? Only then does an
        # object's wandering say something about the object and not about the view of it.
        walk.append((now, t.x, t.y))
        while now - walk[0][0] > 4.:
            walk.pop(0)
        standing = now - walk[0][0] > 3.5 and max(math.hypot(x - t.x, y - t.y) for _, x, y in walk) < 0.05
        fresh = np.concatenate([xy for stamp, xy, _ in recent if now - stamp < 0.35])
        for xy, height in group(np.concatenate([xy for _, xy, _ in recent]),
                                np.concatenate([height for _, _, height in recent])):
            key, shape, moved = tracks.update(xy, height, now)
            restless = tracks.restlessness(key, fresh, now)
            tracks.velocity(key, now)
            if standing and restless is not None and args.person_by == 'motion':
                moved = tracks.alive(key, restless > RESTLESS) or moved
            kind = classify(shape, moved, args.person_by)
            tracks.items[key]['kind'] = kind
            marker = Marker()
            marker.header.stamp, marker.header.frame_id = cloud.header.stamp, 'map'
            marker.ns, marker.id = kind, key
            marker.text = '' if restless is None else f'{restless:.3f}'
            marker.type, marker.action = Marker.CYLINDER, Marker.ADD
            place = shape['centre']
            trail = tracks.items[key].get('trail')
            if moved and trail and now - trail[-1][0] < 0.3:
                place = trail[-1][1:]       # a walker: where they are now, not the middle of their trail
            marker.pose.position.x, marker.pose.position.y = map(float, place)
            marker.pose.position.z = static.floor + shape['height'] / 2
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y, marker.scale.z = shape['length'], max(shape['width'], .05), shape['height']
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .2, .8, .6
            marker.lifetime.nanosec = 500_000_000
            message.markers.append(marker)
        tracks.forget(now, np.array([t.x, t.y]))
        publisher.publish(message)
        remembered = tracks.outline_points(static.floor, now, args.predict, np.array([t.x, t.y])).astype('<f4')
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
