"""Shared by both simulators: where the scripted people and boxes are, and the message that reports them."""
from visualization_msgs.msg import Marker, MarkerArray

import scene_map

COLOURS = {'person': (0.2, 0.55, 1.0), 'box': (0.85, 0.45, 0.1), 'panel': (0.93, 0.72, 0.3), 'table': (0.5, 0.35, 0.2)}


class Cast:
    def __init__(self, movers, origin):
        self.movers = list(movers)
        self.origin = origin          # pose of the map frame in scene coordinates
        self.started = None           # simulated time at which the scripts began

    def start(self, now):
        if self.started is None:
            self.started = now

    def positions(self, now):
        elapsed = None if self.started is None else now - self.started
        return [mover.position(elapsed) for mover in self.movers]

    def rectangles(self, now):
        """x, y, half width, half depth, height of each mover, for clearance and ray casting."""
        return [(x, y, *mover.half_extent, mover.height)
                for mover, (x, y) in zip(self.movers, self.positions(now))]

    def markers(self, now, stamp):
        """The true class, place and size of every mover, in the map frame."""
        message = MarkerArray()
        for index, (mover, (x, y)) in enumerate(zip(self.movers, self.positions(now))):
            marker = Marker()
            marker.header.stamp, marker.header.frame_id = stamp, 'map'
            marker.ns, marker.id, marker.text = mover.kind, index, mover.name
            marker.type = Marker.CYLINDER if mover.round else Marker.CUBE
            marker.action = Marker.ADD
            mx, my, _ = scene_map.to_map(self.origin, x, y)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = mx, my, mover.height / 2
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y = 2 * mover.half_extent[0], 2 * mover.half_extent[1]
            marker.scale.z = mover.height
            marker.color.r, marker.color.g, marker.color.b = COLOURS[mover.kind]
            marker.color.a = .9
            message.markers.append(marker)
        return message
