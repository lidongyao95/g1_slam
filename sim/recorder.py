"""Record the simulation to a video: a chase view of the robot with a top-down inset,
the planned path in green and the walked path in blue."""
import shutil
import subprocess
from pathlib import Path

import mujoco
import numpy as np

WIDTH, HEIGHT, FPS = 1280, 720, 10
INSET = (400, 400)


def find_ffmpeg():
    for candidate in (shutil.which('ffmpeg'), Path.home() / 'ff/ffmpeg'):
        if candidate and Path(candidate).is_file():
            return str(candidate)
    return None


class Recorder:
    def __init__(self, model, scene, directory, robot_body):
        self.model = model
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.main = mujoco.Renderer(model, HEIGHT, WIDTH)
        self.top = mujoco.Renderer(model, INSET[1], INSET[0])
        self.chase = mujoco.MjvCamera()
        self.chase.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.chase.trackbodyid = robot_body
        self.chase.distance, self.chase.elevation, self.chase.azimuth = 3.4, -60., 135.
        x0, x1, y0, y1 = scene.floor
        self.above = mujoco.MjvCamera()
        self.above.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.above.lookat[:] = [(x0 + x1) / 2, (y0 + y1) / 2, 0.]
        self.above.distance = 1.25 * max(x1 - x0, y1 - y0)
        self.above.elevation, self.above.azimuth = -90., 90.
        self.next_frame = 0.
        self.trail = []
        self.plan = []
        self.frames = 0
        ffmpeg = find_ffmpeg()
        self.video = None
        if ffmpeg:
            self.video = subprocess.Popen(
                [ffmpeg, '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                 '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', '-', '-pix_fmt', 'yuv420p',
                 '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '23', str(self.directory / 'video.mp4')],
                stdin=subprocess.PIPE)

    def set_plan(self, points):
        self.plan = points

    def draw(self, scene, points, colour, radius, step):
        for a, b in zip(points[::step], points[step::step]):
            if scene.ngeom >= scene.maxgeom:
                return
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                np.zeros(9), np.array(colour, dtype=np.float32))
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, radius,
                                 np.array([a[0], a[1], .03]), np.array([b[0], b[1], .03]))
            scene.ngeom += 1

    def render(self, renderer, camera, data):
        renderer.update_scene(data, camera)
        self.draw(renderer.scene, self.plan, (.1, .9, .2, 1.), .025, 2)
        self.draw(renderer.scene, self.trail, (.15, .45, 1., 1.), .035, 1)
        return renderer.render()

    def step(self, data, position):
        """Call every simulation step; captures a frame when one is due."""
        if data.time < self.next_frame:
            return
        self.next_frame = data.time + 1. / FPS
        if not self.trail or np.hypot(position[0] - self.trail[-1][0], position[1] - self.trail[-1][1]) > .1:
            self.trail.append((float(position[0]), float(position[1])))
            self.trail = self.trail[-400:]
        frame = self.render(self.main, self.chase, data).copy()
        frame[10:10 + INSET[1], WIDTH - INSET[0] - 10:WIDTH - 10] = self.render(self.top, self.above, data)
        if self.video:
            self.video.stdin.write(frame.tobytes())
        if self.frames % (FPS * 5) == 0:      # a still every five seconds
            with open(self.directory / f'frame-{self.frames // (FPS * 5):03d}.ppm', 'wb') as stream:
                stream.write(f'P6\n{WIDTH} {HEIGHT}\n255\n'.encode())
                stream.write(frame.tobytes())
        self.frames += 1

    def close(self):
        if self.video:
            self.video.stdin.close()
            self.video.wait(timeout=60)
