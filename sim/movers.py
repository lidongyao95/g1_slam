"""People and boxes that stand or move around a scene on a script.

A mover visits a list of stops. At each stop it waits, then walks in a straight
line to the next one. The script starts when the test sends its goal, so a person
"blocks the door for 20 seconds, then leaves" means 20 seconds after the robot set off.
"""
import math
from dataclasses import dataclass


@dataclass
class Mover:
    kind: str            # 'person' or 'box'
    stops: list          # (x, y, seconds to wait there)
    speed: float = 0.8   # walking speed between stops, m/s
    loop: bool = False   # go back to the first stop after the last one
    name: str = ''

    @property
    def half_size(self):
        """Half the width of the floor area it covers, in metres."""
        return 0.22 if self.kind == 'person' else 0.35

    @property
    def height(self):
        return 1.7 if self.kind == 'person' else 0.75

    def position(self, elapsed):
        """Where it is `elapsed` seconds after the script started (None before the start)."""
        if elapsed is None or elapsed <= 0:
            return self.stops[0][:2]
        stops = self.stops + [self.stops[0]] if self.loop else self.stops
        legs = []
        for (ax, ay, wait), (bx, by, _) in zip(stops, stops[1:]):
            legs.append((wait, math.hypot(bx - ax, by - ay) / self.speed, (ax, ay), (bx, by)))
        cycle = sum(wait + walk for wait, walk, _, _ in legs)
        if not legs:
            return self.stops[0][:2]
        if self.loop and cycle > 0:
            elapsed %= cycle
        for wait, walk, a, b in legs:
            if elapsed < wait:
                return a
            elapsed -= wait
            if elapsed < walk:
                f = elapsed / walk
                return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
            elapsed -= walk
        return stops[-1][:2]
