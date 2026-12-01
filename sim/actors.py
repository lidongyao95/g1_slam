"""Shared by both simulators: where the scripted people and boxes are, and the message that reports them."""
import math
from visualization_msgs.msg import Marker, MarkerArray

import scene_map

GIVE_WAY = 0.65  # a walking person stops when the robot is this close in front of them (m, centre to
                 # centre): about 10 cm between the bodies, the last moment before touching
SWAY = 0.05      # how far a standing person shifts to each side (m)
COLOURS = {'person': (0.2, 0.55, 1.0), 'box': (0.85, 0.45, 0.1), 'panel': (0.93, 0.72, 0.3), 'table': (0.5, 0.35, 0.2)}


class Cast:
    def __init__(self, movers, origin):
        self.movers = list(movers)
        self.origin = origin          # pose of the map frame in scene coordinates
        self.started = None           # simulated time at which the scripts began
        self.delays = [0.] * len(self.movers)   # seconds each person has spent standing aside so far
        self.last = None
        self.triggered = set()

    def start(self, now):
        if self.started is None:
            self.started = now

    def advance(self, now, robot):
        """Call once per step with the robot's place in the scene. A person about to walk
        into the robot stops until the way is free; nobody walks straight into a robot.
        Anything else in the script (walking past, standing in a doorway) stays as written."""
        if self.started is None:
            return
        step = 0. if self.last is None else now - self.last
        self.last = now
        for index, mover in enumerate(self.movers):
            if mover.trigger and index not in self.triggered:
                tx, ty, radius = mover.trigger
                if math.hypot(robot[0] - tx, robot[1] - ty) <= radius:
                    self.triggered.add(index)
                else:
                    self.delays[index] += step      # still waiting for the robot to come
                continue
            if mover.kind != 'person' or not mover.gives_way:
                continue
            elapsed = now - self.started - self.delays[index]
            x, y = mover.position(elapsed)
            ahead_x, ahead_y = mover.position(elapsed + 0.2)
            heading_x, heading_y = ahead_x - x, ahead_y - y
            to_robot_x, to_robot_y = robot[0] - x, robot[1] - y
            walking = math.hypot(heading_x, heading_y) > 1e-3
            if walking and math.hypot(to_robot_x, to_robot_y) < GIVE_WAY \
                    and to_robot_x * heading_x + to_robot_y * heading_y > 0:
                self.delays[index] += step

    def positions(self, now):
        places = []
        for index, mover in enumerate(self.movers):
            x, y = mover.position(None if self.started is None else now - self.started - self.delays[index])
            if mover.kind == 'person':
                # Nobody stands perfectly still: people shift their weight. A few centimetres
                # to and fro, at a different rhythm along x and y and for each person.
                x += SWAY * math.sin(2 * math.pi * 0.37 * now + 1.7 * index)
                y += SWAY * math.sin(2 * math.pi * 0.23 * now + 2.9 * index + 1.)
            places.append((x, y))
        return places

    def rectangles(self, now):
        """x, y, half width, half depth, height of each mover, for clearance and ray casting."""
        return [(x, y, *mover.half_extent, mover.height)
                for mover, (x, y) in zip(self.movers, self.positions(now))]

    def discs(self, now, kind=None):
        """x, y, radius of the round movers (people, tables), for measuring clearance."""
        return [(x, y, mover.half_extent[0])
                for mover, (x, y) in zip(self.movers, self.positions(now))
                if mover.round and kind in (None, mover.kind)]

    def waited(self):
        """Seconds, summed over everyone, that people have stood waiting for the robot to get out of their way."""
        return float(sum(delay for mover, delay in zip(self.movers, self.delays) if not mover.trigger))

    def markers(self, now, stamp):
        """Every mover in the map frame: person or obstacle, place and size."""
        message = MarkerArray()
        for index, (mover, (x, y)) in enumerate(zip(self.movers, self.positions(now))):
            marker = Marker()
            marker.header.stamp, marker.header.frame_id = stamp, 'map'
            marker.ns, marker.id, marker.text = 'person' if mover.kind == 'person' else 'obstacle', index, mover.name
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
