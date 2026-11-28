#!/usr/bin/env python3
"""Make a video of a simulation run: a chase view of the robot with a top-down inset,
the planned path in green and the walked path in blue.

While the simulation runs, only its state is written down, 30 times a second; that
costs next to nothing. The pictures are drawn afterwards from that record:

    python sim/recorder.py RUN_DIR/frames

Drawing during the run slowed the simulation, and the walking controller, which runs
on the wall clock, then behaved differently from a run without a camera.
"""
import math
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

WIDTH, HEIGHT, FPS = 1280, 720, 30
INSET = (400, 400)


def find_ffmpeg():
    for candidate in (shutil.which('ffmpeg'), Path.home() / 'ff/ffmpeg'):
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


class Recorder:
    """Writes down the state of the simulation as it runs."""

    def __init__(self, scene_path, floor, directory, robot_body, origin):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.header = dict(scene_path=str(scene_path), floor=np.array(floor, dtype=float), robot_body=robot_body)
        self.origin = origin
        self.next_frame = 0.
        self.times, self.qpos, self.mocap_pos, self.mocap_quat = [], [], [], []
        self.plan_times, self.plan_sizes, self.plan_points = [], [], []
        self.pending_plan = None

    def set_plan(self, points):
        """The planner's latest route, given in the map frame; kept in the scene's own frame."""
        c, s = math.cos(self.origin['yaw']), math.sin(self.origin['yaw'])
        self.pending_plan = [(self.origin['x'] + c * x - s * y, self.origin['y'] + s * x + c * y) for x, y in points]

    def step(self, data):
        """Call every simulation step; notes the state when a frame is due."""
        if data.time < self.next_frame:
            return
        self.next_frame = data.time + 1. / FPS
        self.times.append(data.time)
        self.qpos.append(data.qpos.copy())
        self.mocap_pos.append(data.mocap_pos.copy())
        self.mocap_quat.append(data.mocap_quat.copy())
        if self.pending_plan is not None:
            self.plan_times.append(data.time)
            self.plan_sizes.append(len(self.pending_plan))
            self.plan_points.extend(self.pending_plan)
            self.pending_plan = None

    def close(self):
        np.savez_compressed(
            self.directory / 'replay.npz', time=np.array(self.times), qpos=np.array(self.qpos),
            mocap_pos=np.array(self.mocap_pos), mocap_quat=np.array(self.mocap_quat),
            plan_time=np.array(self.plan_times), plan_size=np.array(self.plan_sizes, dtype=int),
            plan_points=np.array(self.plan_points, dtype=float).reshape(-1, 2), **self.header)


def draw(scene, points, colour, radius):
    """Add a line through the points to what the camera sees."""
    for a, b in zip(points[:-1], points[1:]):
        if scene.ngeom >= scene.maxgeom:
            return
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                            np.zeros(9), np.array(colour, dtype=np.float32))
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius,
                             np.array([a[0], a[1], .04]), np.array([b[0], b[1], .04]))
        scene.ngeom += 1


def render(directory):
    """Draw the recorded run: video.mp4 if ffmpeg is there, and a still every five seconds."""
    directory = Path(directory)
    record = np.load(directory / 'replay.npz')
    model = mujoco.MjModel.from_xml_path(str(record['scene_path']))
    data = mujoco.MjData(model)
    main = mujoco.Renderer(model, HEIGHT, WIDTH)
    top = mujoco.Renderer(model, INSET[1], INSET[0])
    robot = int(record['robot_body'])
    chase = mujoco.MjvCamera()
    chase.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    chase.trackbodyid = robot
    chase.distance, chase.elevation, chase.azimuth = 3.4, -60., 135.
    x0, x1, y0, y1 = record['floor']
    above = mujoco.MjvCamera()
    above.type = mujoco.mjtCamera.mjCAMERA_FREE
    above.lookat[:] = [(x0 + x1) / 2, (y0 + y1) / 2, 0.]
    above.distance = 1.25 * max(x1 - x0, y1 - y0)
    above.elevation, above.azimuth = -90., 90.
    video = None
    ffmpeg = find_ffmpeg()
    if ffmpeg:
        video = subprocess.Popen(
            [ffmpeg, '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', '-', '-pix_fmt', 'yuv420p',
             '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', str(directory / 'video.mp4')],
            stdin=subprocess.PIPE)
    plan_ends = np.cumsum(record['plan_size'])
    trail, plan, next_plan = [], [], 0
    for index, moment in enumerate(record['time']):
        data.qpos[:] = record['qpos'][index]
        data.mocap_pos[:] = record['mocap_pos'][index]
        data.mocap_quat[:] = record['mocap_quat'][index]
        mujoco.mj_forward(model, data)
        while next_plan < len(plan_ends) and record['plan_time'][next_plan] <= moment:
            plan = record['plan_points'][plan_ends[next_plan] - record['plan_size'][next_plan]:plan_ends[next_plan]][::2]
            next_plan += 1
        position = data.xpos[robot]
        if not trail or np.hypot(position[0] - trail[-1][0], position[1] - trail[-1][1]) > .1:
            trail.append((float(position[0]), float(position[1])))
        pictures = []
        for renderer, camera, width in ((main, chase, 1.), (top, above, 2.5)):
            renderer.update_scene(data, camera)
            draw(renderer.scene, plan, (.1, .9, .2, 1.), .02 * width)
            draw(renderer.scene, trail[-600:], (.15, .45, 1., 1.), .03 * width)
            pictures.append(renderer.render())
        frame = pictures[0].copy()
        frame[10:10 + INSET[1], WIDTH - INSET[0] - 10:WIDTH - 10] = pictures[1]
        if video:
            video.stdin.write(frame.tobytes())
        if index % (FPS * 5) == 0:
            with open(directory / f'frame-{index // (FPS * 5):03d}.ppm', 'wb') as stream:
                stream.write(f'P6\n{WIDTH} {HEIGHT}\n255\n'.encode())
                stream.write(frame.tobytes())
    if video:
        video.stdin.close()
        video.wait(timeout=120)
    print(f'{len(record["time"])} frames, {record["time"][-1] - record["time"][0]:.1f} s')


if __name__ == '__main__':
    render(sys.argv[1])
