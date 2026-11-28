"""Scenes for the simulated G1: where the walls are, where the robot starts, where it should go.

A scene is plain data. `sensors.py` turns it into a MuJoCo model, and `scene_map.py`
turns the same geometry into a point cloud so a map can be made without walking the scene.
"""
import random
from dataclasses import dataclass, field

WALL_HEIGHT = 3.0
PANEL_HEIGHT = 0.8        # maze panels are low enough for the lidar to see over
PANEL_THICKNESS = 0.04


@dataclass
class Box:
    """An axis-aligned block standing on the floor."""
    x: float
    y: float
    half_x: float
    half_y: float
    height: float
    kind: str = 'wall'     # wall, panel or furniture; only used for colour and reports


@dataclass
class Scene:
    name: str
    boxes: list
    floor: tuple                      # xmin, xmax, ymin, ymax of the walkable area
    start: tuple = (0.0, 0.0, 0.0)    # x, y, yaw
    goals: dict = field(default_factory=dict)
    obstacle: tuple = (2.2, 0.4)      # where the test obstacle appears when it is switched on
    route: list = field(default_factory=list)   # corners the mapping gantry visits, starting at `start`
    corridor: float = 0.0             # width of the narrowest corridor in metres; 0 for open scenes


def room():
    """The original test room: 12 m x 8 m with three pieces of furniture."""
    boxes = [Box(0, -4, 6, .1, WALL_HEIGHT), Box(0, 4, 6, .1, WALL_HEIGHT),
             Box(-6, 0, .1, 4, WALL_HEIGHT), Box(6, 0, .1, 4, WALL_HEIGHT),
             Box(3, 1.5, .5, .6, 1.6, 'furniture'), Box(-2, -2, .4, .7, 2.0, 'furniture'),
             Box(-3, 2, .8, .4, 1.2, 'furniture')]
    route = [(0, 0), (5, 0), (5, -3.2), (-5, -3.2), (-5, 0), (-5, 3.2), (5, 3.2), (5, 0), (0, 0)]
    return Scene('room', boxes, (-6, 6, -4, 4), goals={'far': (4.5, 3.0), 'near': (3.0, 0.0)}, route=route)


def hall(width, depth, margin=1.5):
    """Walls of the hall a maze stands in, leaving `margin` metres around it."""
    x0, x1, y0, y1 = -margin, width + margin, -margin, depth + margin
    cx, cy, hx, hy = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2
    walls = [Box(cx, y0, hx, .1, WALL_HEIGHT), Box(cx, y1, hx, .1, WALL_HEIGHT),
             Box(x0, cy, .1, hy, WALL_HEIGHT), Box(x1, cy, .1, hy, WALL_HEIGHT)]
    return walls, (x0, x1, y0, y1)


def panels(edges, pitch):
    """Turn grid edges into panels. An edge joins two neighbouring grid nodes, e.g. ((0, 0), (1, 0))."""
    result = []
    for (ax, ay), (bx, by) in sorted(edges):
        cx, cy = (ax + bx) / 2 * pitch, (ay + by) / 2 * pitch
        along = pitch / 2 + PANEL_THICKNESS / 2
        if ay == by:
            result.append(Box(cx, cy, along, PANEL_THICKNESS / 2, PANEL_HEIGHT, 'panel'))
        else:
            result.append(Box(cx, cy, PANEL_THICKNESS / 2, along, PANEL_HEIGHT, 'panel'))
    return result


def edge(a, b):
    return (a, b) if a <= b else (b, a)


def border(columns, rows, x0=0, y0=0):
    """Edges around a block of cells whose lower-left node is (x0, y0)."""
    edges = set()
    for i in range(columns):
        edges.add(edge((x0 + i, y0), (x0 + i + 1, y0)))
        edges.add(edge((x0 + i, y0 + rows), (x0 + i + 1, y0 + rows)))
    for j in range(rows):
        edges.add(edge((x0, y0 + j), (x0, y0 + j + 1)))
        edges.add(edge((x0 + columns, y0 + j), (x0 + columns, y0 + j + 1)))
    return edges


def cell_center(i, j, pitch):
    return ((i + .5) * pitch, (j + .5) * pitch)


def traverse(columns, rows, walls, pitch, start=(0, 0)):
    """Cell centres visited when walking every passage of a maze and returning to the start.

    A passage joins two neighbouring cells with no panel between them. Every passage is
    walked in both directions, so every wall is seen from each side it faces.
    """
    def open_between(a, b):
        (ai, aj), (bi, bj) = a, b
        if ai != bi:
            x = max(ai, bi)
            return edge((x, aj), (x, aj + 1)) not in walls
        y = max(aj, bj)
        return edge((ai, y), (ai + 1, y)) not in walls

    visited, walked, route = {start}, set(), [cell_center(*start, pitch)]

    def walk(cell):
        i, j = cell
        for neighbour in ((i + 1, j), (i, j + 1), (i - 1, j), (i, j - 1)):
            ni, nj = neighbour
            passage = frozenset((cell, neighbour))
            if not (0 <= ni < columns and 0 <= nj < rows) or passage in walked or not open_between(cell, neighbour):
                continue
            walked.add(passage)
            route.append(cell_center(ni, nj, pitch))
            if neighbour not in visited:
                visited.add(neighbour)
                walk(neighbour)
            route.append(cell_center(i, j, pitch))

    walk(start)
    return route


def maze_loop(corridor=1.0, size=5):
    """A ring corridor around a closed block, like the character 回. Two routes join any two cells."""
    pitch = corridor + PANEL_THICKNESS
    edges = border(size, size) | border(size - 2, size - 2, 1, 1)
    walls, floor = hall(size * pitch, size * pitch)
    start = cell_center(0, 0, pitch)
    return Scene('maze-loop', walls + panels(edges, pitch), floor,
                 start=(*start, 0.0),
                 goals={'opposite': cell_center(size - 1, size - 1, pitch),
                        'side': cell_center(size - 1, 0, pitch)},
                 obstacle=cell_center(size // 2, 0, pitch),
                 route=traverse(size, size, edges, pitch), corridor=corridor)


def maze_complex(corridor=1.0, columns=6, rows=5, extra_openings=4, seed=7):
    """A random maze with a few extra openings, so most cells can be reached by more than one route."""
    pitch = corridor + PANEL_THICKNESS
    rng = random.Random(seed)
    inner = set()
    for i in range(columns):
        for j in range(rows):
            if i + 1 < columns:
                inner.add(edge((i + 1, j), (i + 1, j + 1)))     # wall between (i, j) and (i + 1, j)
            if j + 1 < rows:
                inner.add(edge((i, j + 1), (i + 1, j + 1)))     # wall between (i, j) and (i, j + 1)

    def wall_between(a, b):
        (ai, aj), (bi, bj) = a, b
        if ai != bi:
            x = max(ai, bi)
            return edge((x, aj), (x, aj + 1))
        y = max(aj, bj)
        return edge((ai, y), (ai + 1, y))

    visited, stack = {(0, 0)}, [(0, 0)]
    while stack:                                               # depth-first carving
        i, j = stack[-1]
        neighbours = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                      if 0 <= i + di < columns and 0 <= j + dj < rows and (i + di, j + dj) not in visited]
        if not neighbours:
            stack.pop()
            continue
        chosen = rng.choice(neighbours)
        inner.discard(wall_between((i, j), chosen))
        visited.add(chosen)
        stack.append(chosen)
    for opening in rng.sample(sorted(inner), min(extra_openings, len(inner))):
        inner.discard(opening)
    walls, floor = hall(columns * pitch, rows * pitch)
    edges = border(columns, rows) | inner
    return Scene('maze-complex', walls + panels(edges, pitch), floor,
                 start=(*cell_center(0, 0, pitch), 0.0),
                 goals={'opposite': cell_center(columns - 1, rows - 1, pitch),
                        'side': cell_center(columns - 1, 0, pitch)},
                 obstacle=cell_center(columns // 2, rows // 2, pitch),
                 route=traverse(columns, rows, edges, pitch), corridor=corridor)


SCENES = {
    'room': room,
    'maze-loop': maze_loop,
    'maze-loop-80': lambda: maze_loop(corridor=0.8),
    'maze-complex': maze_complex,
    'maze-complex-80': lambda: maze_complex(corridor=0.8),
    'maze-huge': lambda: maze_complex(columns=15, rows=12, extra_openings=14, seed=11),
    'maze-huge-80': lambda: maze_complex(corridor=0.8, columns=15, rows=12, extra_openings=14, seed=11),
}


def load(name):
    if name not in SCENES:
        raise ValueError(f'Unknown scene {name!r}; choose from {", ".join(SCENES)}')
    scene = SCENES[name]()
    scene.name = name
    return scene
