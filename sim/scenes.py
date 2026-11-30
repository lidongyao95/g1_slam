"""Scenes for the simulated G1: where the walls are, where the robot starts, where it should go.

A scene is plain data. `sensors.py` turns it into a MuJoCo model, and `scene_map.py`
turns the same geometry into a point cloud so a map can be made without walking the scene.
"""
import random
from dataclasses import dataclass, field

from movers import Mover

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
    # What a scene does not declare, the launcher refuses: goals, casts and obstacles below
    # are the whole list of what can be asked of it (`./g1_slam sim scenes` prints them).
    obstacle: tuple = ()              # where the obstacle of --obstacle-after appears; () = not offered
    obstacle_goal: str = ''           # the goal whose way that obstacle blocks
    moving_obstacle: tuple = ()       # the two ends between which the panel of --moving-obstacle moves
    route: list = field(default_factory=list)   # corners the mapping gantry visits, starting at `start`
    corridor: float = 0.0             # width of the narrowest corridor in metres; 0 for open scenes
    actors: dict = field(default_factory=dict)  # named casts of people and boxes, chosen with --actors


def room():
    """The original test room: 12 m x 8 m with three pieces of furniture."""
    boxes = [Box(0, -4, 6, .1, WALL_HEIGHT), Box(0, 4, 6, .1, WALL_HEIGHT),
             Box(-6, 0, .1, 4, WALL_HEIGHT), Box(6, 0, .1, 4, WALL_HEIGHT),
             Box(3, 1.5, .5, .6, 1.6, 'furniture'), Box(-2, -2, .4, .7, 2.0, 'furniture'),
             Box(-3, 2, .8, .4, 1.2, 'furniture')]
    route = [(0, 0), (5, 0), (5, -3.2), (-5, -3.2), (-5, 0), (-5, 3.2), (5, 3.2), (5, 0), (0, 0)]
    return Scene('room', boxes, (-6, 6, -4, 4), goals={'far': (4.5, 3.0), 'near': (3.0, 0.0)}, route=route,
                 obstacle=(2.2, 0.4), obstacle_goal='near', moving_obstacle=((2.2, -1.2), (2.2, 1.2)))


def plaza():
    """An open square, 18 m x 12 m, with four planters. People cross it in every direction."""
    boxes = [Box(9, 0, 9, .1, WALL_HEIGHT), Box(9, 12, 9, .1, WALL_HEIGHT),
             Box(0, 6, .1, 6, WALL_HEIGHT), Box(18, 6, .1, 6, WALL_HEIGHT)]
    boxes += [Box(x, y, .5, .5, 1.0, 'furniture') for x in (5, 13) for y in (3.5, 8.5)]
    route = [(1.5, 1.5), (16.5, 1.5), (16.5, 6), (1.5, 6), (1.5, 10.5), (16.5, 10.5),
             (16.5, 6), (9, 6), (9, 1.5), (1.5, 1.5)]
    # Ten people walking to and fro on their own lines, at different speeds and rhythms.
    lines = [((1, 2.5), (17, 2.5), .9, 0), ((17, 4.6), (1, 4.6), .7, 2), ((1, 6.0), (17, 6.0), 1.1, 1),
             ((17, 7.4), (1, 7.4), .8, 0), ((1, 9.6), (17, 9.6), 1.0, 3),
             ((3, 1), (3, 11), .8, 1), ((7, 11), (7, 1), 1.0, 0), ((9.5, 1), (9.5, 11), .7, 2),
             ((11, 11), (11, 1), .9, 0), ((15, 1), (15, 11), 1.1, 1)]
    crowd = [Mover('person', [(*a, wait), (*b, wait)], speed=speed, loop=True, name=f'walker {i + 1}')
             for i, (a, b, speed, wait) in enumerate(lines)]
    return Scene('plaza', boxes, (0, 18, 0, 12), start=(1.5, 1.5, 0.),
                 goals={'across': (16.5, 10.5), 'east': (16.5, 1.5), 'north': (1.5, 10.5)},
                 obstacle=(9, 6), obstacle_goal='across', route=route, actors={
                     'crowd': crowd, 'few': crowd[::3],
                     # Three people who do not look where they are going cross the robot's way
                     # to the far corner. Nobody stops for the robot here.
                     # Two people step out across the robot's way to the far corner, each timed to
                     # reach the crossing point when the robot does (they walk 1 m/s, the robot
                     # about 0.7). They do not look and do not stop. A robot that only reacts to
                     # what is in front of it now gets walked into.
                     'ambush': [Mover('person', [(11.26, 2.67, 0), (7.14, 9.53, 0)], speed=1.0, name='first',
                                      trigger=(9.2, 6.1, 2.8), gives_way=False),
                                Mover('person', [(11.53, 11.01, 0), (14.61, 5.87, 0)], speed=1.0, name='second',
                                      trigger=(13.07, 8.44, 2.1), gives_way=False)],
                     'crossers': [Mover('person', [(x, 1., wait), (x, 11., wait)], speed=speed, loop=True,
                                        name=f'crosser {i + 1}', gives_way=False)
                                  for i, (x, speed, wait) in enumerate([(6, .8, 0), (9, 1.0, 1), (12, .9, 2)])]})


def wall(axis, at, start, end, gaps=(), height=WALL_HEIGHT, half_thickness=0.05):
    """A straight wall along `axis` ('x' or 'y') at coordinate `at`, with door gaps (from, to)."""
    pieces, cursor = [], start
    for gap_from, gap_to in sorted(gaps) + [(end, end)]:
        if gap_from > cursor:
            middle, half = (cursor + gap_from) / 2, (gap_from - cursor) / 2
            pieces.append(Box(middle, at, half, half_thickness, height) if axis == 'x'
                          else Box(at, middle, half_thickness, half, height))
        cursor = gap_to
    return pieces


def office():
    """Four rooms off a corridor. Room B has two ways in (its door and a passage from room A);
    rooms C and D have one door each, so anything standing in that door blocks the only way."""
    boxes = (wall('x', 0, 0, 14) + wall('x', 9, 0, 14) + wall('y', 0, 0, 9) + wall('y', 14, 0, 9)
             + wall('x', 3.5, 0, 14, gaps=[(2.5, 3.5), (10.5, 11.5)])      # rooms A, B | corridor
             + wall('x', 5.5, 0, 14, gaps=[(2.5, 3.5), (10.5, 11.5)])      # corridor | rooms C, D
             + wall('y', 7, 0, 3.5, gaps=[(1.2, 2.2)])                     # A | B, with a passage
             + wall('y', 7, 5.5, 9)                                        # C | D
             + [Box(5, 2.7, .6, .35, .75, 'furniture'), Box(9.2, .6, .6, .35, .75, 'furniture'),
                Box(5.5, 8.3, .6, .35, .75, 'furniture'), Box(13.2, 8.2, .35, .6, .75, 'furniture')])
    route = [(1.5, 1.5), (3, 1.5), (3, 4.5), (.8, 4.5), (13.2, 4.5), (11, 4.5), (11, 1.7), (12.5, 1.7),
             (3, 1.7), (3, 4.5), (3, 7.5), (1.5, 7.5), (5.5, 7.5), (3, 7.5), (3, 4.5), (11, 4.5),
             (11, 7.5), (12.5, 7.5), (8.5, 7.5), (11, 7.5), (11, 4.5), (3, 4.5), (3, 1.5), (1.5, 1.5)]
    actors = {
        # Someone stands in the only door to room D for a while, then walks into the room.
        'door': [Mover('person', [(11, 5.5, 25), (8.5, 7.8, 0)], name='visitor')],
        # Someone stays in that door for good.
        'door-forever': [Mover('person', [(11, 5.5, 0)], name='visitor')],
        # A box is left in that door.
        'box-door': [Mover('box', [(11, 5.5, 0)], name='parcel')],
        # A round table or a panel is left there instead.
        'table-door': [Mover('table', [(11, 5.5, 0)], name='table')],
        'panel-door': [Mover('panel', [(11, 5.5, 0)], name='panel')],
        # Someone stands in the passage between rooms A and B; the corridor is another way round.
        'passage': [Mover('person', [(7, 1.7, 0)], name='colleague')],
        # One of each kind of thing along the corridor, for testing what the lidar makes of them.
        'gallery': [Mover('person', [(4.5, 5.0, 0)], name='person'), Mover('box', [(6.5, 3.95, 0)], name='box'),
                    Mover('table', [(8.5, 5.0, 0)], name='table'), Mover('panel', [(10.5, 3.9, 0)], name='panel')],
        # Someone paces up and down the corridor.
        'corridor': [Mover('person', [(4, 4.5, 2), (10, 4.5, 2)], speed=.6, loop=True, name='walker')],
        # Someone keeps crossing the corridor, from the door of room D to the door of room B.
        'crossing': [Mover('person', [(11, 6.3, 4), (11, 2.7, 4)], speed=.8, loop=True, name='crosser')],
    }
    return Scene('office', boxes, (0, 14, 0, 9), start=(1.5, 1.5, 0.),
                 goals={'b': (12, 1.5), 'c': (1.5, 7.5), 'd': (12, 7.5), 'corridor': (13, 4.5)},
                 route=route, corridor=1.0, actors=actors)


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
                 obstacle=cell_center(size // 2, 0, pitch), obstacle_goal='side',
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
    'office': office,
    'plaza': plaza,
    'maze-loop': maze_loop,
    'maze-complex': maze_complex,
    'maze-huge': lambda: maze_complex(columns=15, rows=12, extra_openings=14, seed=11),
}


def load(name):
    if name not in SCENES:
        raise ValueError(f'Unknown scene {name!r}; choose from {", ".join(SCENES)}')
    scene = SCENES[name]()
    scene.name = name
    return scene
