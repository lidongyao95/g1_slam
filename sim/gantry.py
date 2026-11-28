"""Motion of the gantry that carries the robot through a scene while a map is built.

The robot hangs from a support that is welded to its pelvis. Moving the support
drags the body through the physics, so the simulated IMU measures real
accelerations instead of values computed from the route. Each straight leg
starts and ends at rest and its speed follows a smooth S-curve, which keeps the
weld from jerking the body.
"""
import math

LIFT = 0.03     # metres the robot is raised so its feet do not drag on the floor


class Route:
    def __init__(self, points, speed=0.5, ramp=1.5):
        """`points` are (x, y) corners; `ramp` is the time in seconds to reach `speed`."""
        corners = [points[0]]
        for point in points[1:]:
            # Drop points that lie on the straight line already being travelled.
            if len(corners) >= 2:
                (ax, ay), (bx, by) = corners[-2], corners[-1]
                cross = (bx - ax) * (point[1] - by) - (by - ay) * (point[0] - bx)
                ahead = (bx - ax) * (point[0] - bx) + (by - ay) * (point[1] - by)
                if abs(cross) < 1e-9 and ahead > 0:
                    corners[-1] = point
                    continue
            corners.append(point)
        self.legs = []
        self.duration = 0.
        for a, b in zip(corners, corners[1:]):
            length = math.hypot(b[0] - a[0], b[1] - a[1])
            if length < 1e-6:
                continue
            # A short leg never reaches full speed: shrink the ramp so the distance still adds up.
            ramp_time = min(ramp, length / speed)
            cruise = length / speed - ramp_time
            total = 2 * ramp_time + cruise
            self.legs.append((self.duration, total, ramp_time, a, b, length, speed))
            self.duration += total
        self.end = points[-1]

    @staticmethod
    def travelled(t, total, ramp, speed):
        """Distance after `t` seconds: speed rises as a half cosine, holds, then falls the same way."""
        def rising(u):
            return speed * (u / 2 - ramp / (2 * math.pi) * math.sin(math.pi * u / ramp))
        if t <= ramp:
            return rising(t)
        if t <= total - ramp:
            return rising(ramp) + speed * (t - ramp)
        return 2 * rising(ramp) + speed * (total - 2 * ramp) - rising(total - t)

    def position(self, t):
        """Support position at `t` seconds after the gantry started."""
        for start, total, ramp, a, b, length, speed in self.legs:
            if t < start + total:
                fraction = self.travelled(max(0., t - start), total, ramp, speed) / length
                return (a[0] + (b[0] - a[0]) * fraction, a[1] + (b[1] - a[1]) * fraction)
        return self.end
