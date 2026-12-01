#!/usr/bin/env python3
"""MuJoCo model of a scene and the simulated IMU / ray-cast LiDAR of the G1.

The upstream robot model is included unchanged. Ground truth is published for
evaluation only and never enters FAST-LIO.
"""
import os
import array
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2, PointField
from geometry_msgs.msg import PoseStamped

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'sim/generated'
COLOURS = {'wall': '.78 .82 .88 1', 'panel': '.93 .72 .30 1', 'furniture': '.55 .62 .72 1'}


def generate(scene, path, fixed_obstacles=(), moving=False, movers=()):
    """Write the MuJoCo model for a scene: the robot, the scene's boxes and the test obstacles."""
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'logs').mkdir(exist_ok=True)
    model = ROOT / '.deps/src/unitree_mujoco/unitree_robots/g1/g1_29dof.xml'
    root = ET.Element('mujoco', model=f'G1 in {scene.name}')
    ET.SubElement(root, 'include', file=str(model))
    ET.SubElement(root, 'compiler', angle='radian', meshdir=str(model.parent / 'meshes'))
    ET.SubElement(root, 'option', timestep='0.002', gravity='0 0 -9.81')
    visual = ET.SubElement(root, 'visual')
    ET.SubElement(visual, 'headlight', ambient='.45 .45 .45',
                  diffuse='.65 .65 .65', specular='.15 .15 .15')
    ET.SubElement(visual, 'global', offwidth='1920', offheight='1080')
    world = ET.SubElement(root, 'worldbody')
    x0, x1, y0, y1 = scene.floor
    ET.SubElement(world, 'light', pos=f'{(x0 + x1) / 2} {(y0 + y1) / 2} 6', dir='0 0 -1',
                  ambient='.35 .35 .35', diffuse='.8 .8 .8')
    ET.SubElement(world, 'geom', name='floor', type='plane', size='30 30 .1',
                  rgba='.38 .44 .5 1', group='2')
    for i, box in enumerate(scene.boxes):
        ET.SubElement(world, 'geom', name=f'scene_{i}', type='box',
                      pos=f'{box.x} {box.y} {box.height / 2}',
                      size=f'{box.half_x} {box.half_y} {box.height / 2}',
                      rgba=COLOURS[box.kind], group='2')
    dynamic_obstacle = ET.SubElement(
        world, 'body', name='nav_dynamic_obstacle', mocap='true', pos='0 0 -5')
    ET.SubElement(
        dynamic_obstacle, 'geom', name='nav_dynamic_obstacle_geom', type='box',
        size='.01 .25 .75' if moving else '.35 .35 .75',
        rgba='.95 .06 .08 1', group='2')
    for index, (x, y) in enumerate(fixed_obstacles, 1):
        body = ET.SubElement(world, 'body', name=f'fixed_obstacle_{index}',
                             mocap='true', pos=f'{x} {y} -5')
        ET.SubElement(body, 'geom', name=f'fixed_obstacle_{index}_geom',
                      type='box', size='.30 .30 .75', rgba='.95 .22 .12 1', group='2')
    for index, mover in enumerate(movers):
        x, y = mover.stops[0][:2]
        body = ET.SubElement(world, 'body', name=f'mover_{index}', mocap='true',
                             pos=f'{x} {y} {mover.height / 2}')
        half_x, half_y = mover.half_extent
        if mover.kind == 'person':
            ET.SubElement(body, 'geom', name=f'mover_{index}_geom', type='cylinder',
                          size=f'{half_x} {mover.height / 2 - .12}', pos='0 0 -.12',
                          rgba='.2 .55 1 1', group='2')
            ET.SubElement(body, 'geom', name=f'mover_{index}_head', type='sphere', size='.12',
                          pos=f'0 0 {mover.height / 2 - .12}', rgba='.95 .8 .7 1', group='2')
        elif mover.kind == 'table':      # a round top on a central leg
            ET.SubElement(body, 'geom', name=f'mover_{index}_geom', type='cylinder',
                          size=f'{half_x} .02', pos=f'0 0 {mover.height / 2 - .02}', rgba='.9 .25 .12 1', group='2')
            ET.SubElement(body, 'geom', name=f'mover_{index}_leg', type='cylinder',
                          size=f'.05 {mover.height / 2 - .02}', pos='0 0 -.02', rgba='.7 .2 .1 1', group='2')
        else:
            colour = '.9 .25 .12 1'      # red: it was not there when the map was made
            ET.SubElement(body, 'geom', name=f'mover_{index}_geom', type='box',
                          size=f'{half_x} {half_y} {mover.height / 2}', rgba=colour, group='2')
    ET.SubElement(world, 'body', name='support', mocap='true', pos='0 0 .793')
    eq = ET.SubElement(root, 'equality')
    ET.SubElement(eq, 'weld', body1='support', body2='pelvis', solref='.004 1')
    ET.ElementTree(root).write(path)


class Sensors(Node):
    def __init__(self, scene_path):
        super().__init__('g1_mujoco_sensors')
        self.model = mujoco.MjModel.from_xml_path(str(scene_path))
        self.data = mujoco.MjData(self.model)
        self.imu = self.create_publisher(Imu, '/livox/imu', 50)
        self.cloud = self.create_publisher(PointCloud2, '/livox/lidar', 10)
        self.truth = self.create_publisher(PoseStamped, '/g1_sim/ground_truth', 10)
        self.imu_site = self.model.site('imu').id
        self.base = self.model.body('pelvis').id
        # 400 directions round by 50 up and down, 20000 rays a scan, shifted by a random
        # fraction of the ray spacing every scan: about what the MID-360 on the robot gives.
        # With 5040 rays that were the same every scan the map came out tilted by 0.2 degrees,
        # because the first scans after setting off had only a sparse map to register against;
        # with this pattern by 0.02 degrees. The rest of the stack is set up for this density.
        # FAST-LIO keeps one core busy with 20000 points a scan, so while navigating it uses
        # every third (point_filter_num in g1_walking.yaml); mapping uses them all.
        around, upward = map(int, os.environ.get('G1_LIDAR_RAYS', '400x50').split('x'))
        self.ray_shift = os.environ.get('G1_LIDAR_SHIFT', '1') == '1'
        self.ray_azimuth = np.linspace(-np.pi, np.pi, around, endpoint=False)
        self.ray_elevation = np.deg2rad(np.linspace(-52, 25, upward))
        self.ray_random = np.random.default_rng(0)
        self.rays = self.ray_pattern(0., 0.)
        # Scene geometry is in group 2, so the lidar never hits the robot's own body.
        self.groups = np.array([0, 0, 1, 0, 0, 0], dtype=np.uint8)
        self.next_scan = 0.
        self.imu_msg = Imu()
        self.imu_msg.header.frame_id = 'imu_link'
        self.imu_quat = self.data.sensor('imu_quat').data
        self.imu_gyro = self.data.sensor('imu_gyro').data
        self.imu_acc = self.data.sensor('imu_acc').data
        self.epoch_ns = self.get_clock().now().nanoseconds
        mujoco.mj_forward(self.model, self.data)

    def apply_control(self):
        raise NotImplementedError

    def ray_pattern(self, azimuth_shift, elevation_shift):
        """Unit vectors of the ray pattern in the lidar's frame, shifted by the given angles."""
        az, el = np.meshgrid(self.ray_azimuth + azimuth_shift, self.ray_elevation + elevation_shift)
        return np.ascontiguousarray(np.column_stack([
            (np.cos(el) * np.cos(az)).ravel(), (np.cos(el) * np.sin(az)).ravel(), np.sin(el).ravel()]))

    def cast_rays(self, origin, directions, geomids, distances):
        mujoco.mj_multiRay(self.model, self.data, origin, directions.ravel(),
                          self.groups, 1, self.base, geomids, distances, None,
                          len(directions), 30.)

    def step(self):
        self.apply_control()
        # Update the mocap target and sample the IMU at EVERY physics step.
        # Decimating a stepped constraint acceleration aliases its impulses.
        mujoco.mj_step(self.model, self.data)
        # Rendering can stall wall-clock publication. Keep IMU integration and
        # LiDAR acquisition stamps tied to the same MuJoCo time, epoch aligned.
        stamp = rclpy.time.Time(nanoseconds=self.epoch_ns + round(self.data.time*1e9)).to_msg()
        msg = self.imu_msg
        msg.header.stamp = stamp
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = self.imu_quat.tolist()
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = self.imu_gyro.tolist()
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = self.imu_acc.tolist()
        self.imu.publish(msg)
        if self.data.time >= self.next_scan:
            self.next_scan = self.data.time + .1
            rotation = self.data.site_xmat[self.imu_site].reshape(3, 3)
            origin = self.data.site_xpos[self.imu_site] + rotation @ np.array([0., 0., .45])
            if self.ray_shift:
                self.rays = self.ray_pattern(
                    self.ray_random.uniform(0, self.ray_azimuth[1] - self.ray_azimuth[0]),
                    self.ray_random.uniform(0, self.ray_elevation[1] - self.ray_elevation[0]))
            directions = np.ascontiguousarray(self.rays @ rotation.T)
            distances = np.empty(len(directions))
            geomids = np.empty(len(directions), dtype=np.int32)
            self.cast_rays(origin, directions, geomids, distances)
            valid = (distances > .5) & (distances < 30.)
            xyz = self.rays[valid] * distances[valid, None]
            packed = np.column_stack([xyz, np.ones(len(xyz))]).astype('<f4')
            pc = PointCloud2()
            pc.header.stamp, pc.header.frame_id = stamp, 'lidar_link'
            pc.height, pc.width = 1, len(packed)
            pc.fields = [PointField(name=name, offset=4*i, datatype=7, count=1)
                         for i, name in enumerate(['x', 'y', 'z', 'intensity'])]
            pc.point_step, pc.row_step, pc.is_dense = 16, 16*len(packed), True
            # An array skips the per-byte type check that assigning bytes triggers in rclpy,
            # which used to cost a third of the simulator's time.
            pc.data = array.array('B', packed.tobytes())
            self.cloud.publish(pc)
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = stamp, 'map'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, self.data.site_xpos[self.imu_site])
            pose.pose.orientation = msg.orientation
            self.truth.publish(pose)

