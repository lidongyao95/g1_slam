#!/usr/bin/env python3
"""Single MuJoCo owner; official low-level DDS + independent ROS sensors."""
import argparse
import ctypes
import math
import time
import numpy as np
import mujoco
import rclpy
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger, SetBool
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from nav_msgs.msg import Path as PlanMsg
from std_msgs.msg import Bool, Float32, Float32MultiArray
from sensors import Sensors, generate, ROOT, OUT
import scenes
import gantry
import scene_map
from actors import Cast
from action_msgs.msg import GoalStatusArray
from visualization_msgs.msg import MarkerArray

FIXED_OBSTACLE_PRESETS = ((3.6, -2.4), (-3.8, -2.6), (1.3, 2.1))


class WalkingSim(Sensors):
    def __init__(self, domain, scene, scene_path, start_x=0., start_y=0., start_yaw=0.,
                 obstacle_x=2.2, obstacle_y=.4,
                 fixed_obstacles=(), moving_to=None, moving_speed=.2,
                 show_moving=False, show_fixed=False, gantry_route=None, cast=None):
        super().__init__(scene_path)
        self.scene=scene
        self.cast=cast
        self.contacts=0
        # Mapping gantry: the support stays attached and carries the robot along the route.
        self.gantry=gantry_route
        self.gantry_started=None
        self.gantry_done=False
        self.model.qpos0[0:2]=[start_x,start_y]
        self.model.qpos0[3:7]=[math.cos(start_yaw/2),0.,0.,math.sin(start_yaw/2)]
        support=self.model.body('support')
        support.pos[0:2]=[start_x,start_y]
        if self.gantry:
            support.pos[2]+=gantry.LIFT
            self.model.qpos0[2]+=gantry.LIFT
        support.quat[:]=self.model.qpos0[3:7]
        mujoco.mj_resetData(self.model,self.data);mujoco.mj_forward(self.model,self.data)
        self.support_mocap=int(self.model.body_mocapid[support.id])
        self.epoch_ns=0
        self.dds=ctypes.CDLL(str(ROOT/'.deps/controller-build/libg1_dds_bridge.so'))
        ptr=ctypes.POINTER(ctypes.c_double)
        self.dds.bridge_init.argtypes=[ctypes.c_int]
        self.dds.bridge_step.argtypes=[ptr]*6+[ctypes.c_int]
        self.dds.bridge_init(domain)
        self.ptr=ptr
        self.obstacle_xy=[float(obstacle_x),float(obstacle_y)]
        self.obstacle_active=False
        obstacle_body=self.model.body('nav_dynamic_obstacle').id
        self.obstacle_mocap_id=int(self.model.body_mocapid[obstacle_body])
        self.moving_to = moving_to
        self.moving_speed = moving_speed
        self.fixed_obstacles = fixed_obstacles
        self.fixed_ids = [
            int(self.model.body(f'fixed_obstacle_{i}').mocapid[0])
            for i in range(1, len(fixed_obstacles) + 1)
        ]
        self.show_moving = show_moving
        self.show_fixed = show_fixed
        self.reset_obstacles()
        self.fresh=False;self.reset_wall=False
        self.clock_pub=self.create_publisher(Clock,'/clock',10)
        self.joint_pub=self.create_publisher(JointState,'/joint_states',10)
        self.released_pub=self.create_publisher(Bool,'/g1/released',10)
        self.obstacle_pub=self.create_publisher(Bool,'/g1/obstacle_active',10)
        self.obstacle_pose_pub=self.create_publisher(PoseStamped,'/g1/obstacle_pose',10)
        self.create_service(Trigger,'/g1/release',self.release)
        self.create_service(Trigger,'/g1/gantry_start',self.start_gantry)
        self.create_service(Trigger,'/g1/actors_start',self.start_actors)
        # People set off with the first goal, whether it comes from --goal or from RViz.
        self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',self.on_goal_status,10)
        self.objects_pub=self.create_publisher(MarkerArray,'/g1_sim/objects',10)
        self.seen_pub=self.create_publisher(MarkerArray,'/g1/objects',10)
        self.truth_objects=False
        self.mover_ids=[int(self.model.body(f'mover_{i}').mocapid[0]) for i in range(len(cast.movers))] if cast else []
        self.gantry_pub=self.create_publisher(Bool,'/g1/gantry_done',10)
        self.create_service(Trigger,'/g1/reset',self.reset)
        self.create_service(SetBool,'/g1/obstacle',self.obstacle)
        for index in range(len(self.fixed_ids)):
            self.create_service(
                SetBool, f'/g1/fixed_obstacle_{index + 1}',
                lambda req, res, index=index: self.set_fixed_obstacle(index, req, res))
        self.get_logger().info('DDS mode: base held until /g1/release, no scripted translation or internal PD')
        # Corners of every robot geom's bounding box, used to report how much floor the body covers.
        root=self.model.body_rootid[self.base]
        self.body_geoms=np.array([g for g in range(self.model.ngeom)
                                  if self.model.body_rootid[self.model.geom_bodyid[g]]==root])
        signs=np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)],dtype=float)
        box=self.model.geom_aabb[self.body_geoms]
        self.body_corners=box[:,None,:3]+signs[None]*box[:,None,3:]
        self.extent_pub=self.create_publisher(Float32MultiArray,'/g1_sim/body_extent',10)
        self.clearance_pub=self.create_publisher(Float32MultiArray,'/g1_sim/clearance',10)
        self.people_gap=100.
        self.floor_geom=self.model.geom('floor').id
        self.robot_geoms=set(self.body_geoms.tolist())
        self.scene_rectangles=np.array([(b.x,b.y,b.half_x,b.half_y) for b in self.scene.boxes])
        self.obstacle_size=self.model.geom('nav_dynamic_obstacle_geom').size[:2].copy()
        # Pointers into the simulation state for the controller bridge. MuJoCo keeps these
        # buffers in place, so they are looked up once instead of on every physics step.
        self.torque=np.zeros(29)
        self.bridge_args=[np.ascontiguousarray(x,dtype=np.float64).ctypes.data_as(self.ptr) for x in (
            self.data.qpos[7:],self.data.qvel[6:],self.data.sensor('imu_quat').data,
            self.data.sensor('imu_gyro').data,self.data.sensor('imu_acc').data,self.torque)]
        self.torque_low=self.model.actuator_ctrlrange[:,0].copy()
        self.torque_high=self.model.actuator_ctrlrange[:,1].copy()
    def clearance(self):
        """Horizontal gap between the robot's body and the nearest wall or obstacle, in metres."""
        rotation=self.data.geom_xmat[self.body_geoms].reshape(-1,3,3)
        corners=np.einsum('gij,gcj->gci',rotation,self.body_corners)+self.data.geom_xpos[self.body_geoms][:,None]
        points=corners.reshape(-1,3)[:,:2]
        extra=[]
        if self.obstacle_active:
            extra.append((*self.data.mocap_pos[self.obstacle_mocap_id][:2],*self.obstacle_size))
        for mocap in self.fixed_ids:
            x,y,z=self.data.mocap_pos[mocap]
            if z>0:extra.append((x,y,.30,.30))
        discs=[]
        if self.cast:
            # People and tables are round; measuring to their bounding square would report
            # a touch when the robot passes a corner that is not there.
            discs=self.cast.discs(self.data.time)
            extra.extend(r[:4] for r,m in zip(self.cast.rectangles(self.data.time),self.cast.movers) if not m.round)
        r=np.vstack([self.scene_rectangles,extra]) if extra else self.scene_rectangles
        gap=np.abs(points[:,None,:]-r[None,:,:2])-r[None,:,2:]
        outside=np.linalg.norm(np.maximum(gap,0.),axis=2)
        inside=np.minimum(gap.max(axis=2),0.)
        nearest=float((outside+inside).min())
        for x,y,radius in discs:
            nearest=min(nearest,float(np.hypot(points[:,0]-x,points[:,1]-y).min()-radius))
        # The gap to the nearest person on its own (100 when there is nobody).
        self.people_gap=min([float(np.hypot(points[:,0]-x,points[:,1]-y).min()-radius)
                             for x,y,radius in (self.cast.discs(self.data.time,'person') if self.cast else [])],default=100.)
        return nearest
    def count_contacts(self):
        """Count checks (50 a second) in which the robot touches anything but the floor."""
        for contact in self.data.contact:
            a,b=int(contact.geom1),int(contact.geom2)
            if (a in self.robot_geoms)!=(b in self.robot_geoms) and self.floor_geom not in (a,b):
                self.contacts+=1
                return
    def body_extent(self):
        """Floor area covered by the robot in the heading-aligned frame of base_footprint: xmin, xmax, ymin, ymax."""
        rotation=self.data.geom_xmat[self.body_geoms].reshape(-1,3,3)
        corners=np.einsum('gij,gcj->gci',rotation,self.body_corners)+self.data.geom_xpos[self.body_geoms][:,None]
        offset=corners.reshape(-1,3)[:,:2]-self.data.site_xpos[self.imu_site][:2]
        forward=self.data.site_xmat[self.imu_site].reshape(3,3)[:2,0]
        forward=forward/np.linalg.norm(forward)
        along=offset@forward;across=offset@np.array([-forward[1],forward[0]])
        # After the four extents: how far the body reaches in each of twelve 30-degree
        # directions, counted anticlockwise from straight ahead.
        sector=np.floor((np.arctan2(across,along)%(2*np.pi))/(np.pi/6)).astype(int)
        reach=np.zeros(12);np.maximum.at(reach,sector,np.hypot(along,across))
        return [float(along.min()),float(along.max()),float(across.min()),float(across.max()),*reach.tolist()]
    def on_goal_status(self,m):
        if self.cast and self.cast.started is None and any(s.status in (1,2) for s in m.status_list):
            self.cast.start(self.data.time)
            self.get_logger().info('First goal received: the people set off')
    def start_actors(self,req,res):
        if self.cast:self.cast.start(self.data.time)
        res.success=True
        return res
    def start_gantry(self,req,res):
        res.success=self.gantry is not None and self.gantry_started is None
        if res.success:self.gantry_started=self.data.time
        res.message=f'Gantry route takes {self.gantry.duration:.0f} s' if res.success else 'No gantry route to start'
        return res
    def release(self,req,res):
        res.success=self.fresh
        if self.fresh:self.data.eq_active[0]=False
        res.message='Base released' if self.fresh else 'No fresh LowCmd; keeping support'
        return res
    def reset(self,req,res):
        mujoco.mj_resetData(self.model,self.data);mujoco.mj_forward(self.model,self.data)
        self.reset_obstacles()
        self.contacts=0
        if self.cast:self.cast.started=None
        self.epoch_ns=0;self.next_scan=0.;self.reset_wall=True
        res.success=True;res.message='Reset; restart localization after controller is ready'
        return res
    def reset_obstacles(self):
        self.set_obstacle(self.show_moving)
        for index in range(len(self.fixed_ids)):
            self.place_fixed_obstacle(index, self.show_fixed)

    def set_obstacle(self,active):
        self.obstacle_active=bool(active)
        self.obstacle_started = self.data.time
        z=.75 if self.obstacle_active else -5.
        self.data.mocap_pos[self.obstacle_mocap_id]=[self.obstacle_xy[0],self.obstacle_xy[1],z]
    def obstacle(self,req,res):
        self.set_obstacle(req.data)
        res.success=True
        res.message=('Dynamic obstacle placed' if req.data else 'Dynamic obstacle removed')
        self.get_logger().warn(res.message+f' at ({self.obstacle_xy[0]:.2f}, {self.obstacle_xy[1]:.2f})')
        return res
    def place_fixed_obstacle(self, index, active):
        x, y = self.fixed_obstacles[index]
        self.data.mocap_pos[self.fixed_ids[index]] = [x, y, .75 if active else -5.]

    def set_fixed_obstacle(self, index, req, res):
        self.place_fixed_obstacle(index, req.data)
        res.success = True
        res.message = f'Fixed obstacle {index + 1}: {"placed" if req.data else "removed"}'
        return res

    def carry(self):
        """Move the support along the route and hold the joints at their zero pose."""
        if self.gantry_started is not None:
            elapsed=self.data.time-self.gantry_started
            self.data.mocap_pos[self.support_mocap,:2]=self.gantry.position(elapsed)
            self.gantry_done=elapsed>=self.gantry.duration+1.
        self.data.ctrl[:]=np.clip(-80*self.data.qpos[7:]-3*self.data.qvel[6:],
                                  self.model.actuator_ctrlrange[:,0],self.model.actuator_ctrlrange[:,1])
    def apply_control(self):
        if self.cast and int(self.data.time*500)%5==0:
            self.cast.advance(self.data.time,self.data.xpos[self.base][:2])
            for mocap,(x,y) in zip(self.mover_ids,self.cast.positions(self.data.time)):
                self.data.mocap_pos[mocap,:2]=(x,y)
        if self.gantry:
            self.carry()
            return
        if self.obstacle_active and self.moving_to is not None:
            start = np.asarray(self.obstacle_xy)
            offset = np.asarray(self.moving_to) - start
            distance = np.linalg.norm(offset)
            travelled = (self.data.time - self.obstacle_started) * self.moving_speed
            phase = (travelled / distance) % 2.
            self.data.mocap_pos[self.obstacle_mocap_id, :2] = start + offset * (1. - abs(1. - phase))
        self.torque[:]=0.
        self.fresh=bool(self.dds.bridge_step(*self.bridge_args,round(self.data.time*1000)))
        np.clip(self.torque,self.torque_low,self.torque_high,out=self.data.ctrl)
    def step(self):
        super().step()
        if int(self.data.time*500)%10==0:self.count_contacts()
        if int(self.data.time*500)%5==0:   # the clock other nodes follow, 100 times a second
            clock=Clock();clock.clock=rclpy.time.Time(nanoseconds=round(self.data.time*1e9)).to_msg();self.clock_pub.publish(clock)
        if int(self.data.time*500)%10==0:
            msg=JointState();msg.header.stamp=rclpy.time.Time(nanoseconds=round(self.data.time*1e9)).to_msg()
            msg.name=[self.model.joint(i).name for i in range(1,self.model.njnt)]
            msg.position=self.data.qpos[7:].tolist();msg.velocity=self.data.qvel[6:].tolist();self.joint_pub.publish(msg)
        if int(self.data.time*500)%25==0:
            released=Bool();released.data=not bool(self.data.eq_active[0]);self.released_pub.publish(released)
            self.gantry_pub.publish(Bool(data=self.gantry_done))
            if self.cast:
                everyone=self.cast.markers(
                    self.data.time,rclpy.time.Time(nanoseconds=round(self.data.time*1e9)).to_msg())
                self.objects_pub.publish(everyone)
                if self.truth_objects:
                    here=self.data.xpos[self.base][:2]
                    near=MarkerArray()
                    near.markers=[m for m,(x,y) in zip(everyone.markers,self.cast.positions(self.data.time))
                                  if np.hypot(x-here[0],y-here[1])<6.]
                    self.seen_pub.publish(near)
            obstacle=Bool();obstacle.data=self.obstacle_active;self.obstacle_pub.publish(obstacle)
            pose=PoseStamped()
            pose.header.stamp=rclpy.time.Time(nanoseconds=round(self.data.time*1e9)).to_msg()
            pose.header.frame_id='map'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                self.data.mocap_pos[self.obstacle_mocap_id].tolist())
            pose.pose.orientation.w=1.
            self.obstacle_pose_pub.publish(pose)
            self.extent_pub.publish(Float32MultiArray(data=self.body_extent()))
            self.clearance_pub.publish(Float32MultiArray(data=[self.clearance(),float(self.contacts),
                self.cast.waited() if self.cast else 0.,self.people_gap]))

def main():
    p=argparse.ArgumentParser();p.add_argument('--headless',action='store_true');p.add_argument('--domain',type=int,default=72)
    p.add_argument('--scene',default='room',choices=list(scenes.SCENES))
    p.add_argument('--record',help='Directory for a video and stills of the run')
    p.add_argument('--record-title',default='',help='Short title shown in the top left corner of the video')
    p.add_argument('--actors',help='Name of a cast of people and boxes defined by the scene')
    p.add_argument('--truth-objects',action='store_true',
                   help='Report the true class and place of everything within 6 m on /g1/objects, in place of the lidar detector')
    p.add_argument('--map-dir',help='Map in use, so objects are reported in its frame')
    p.add_argument('--gantry',action='store_true',help='Carry the robot along the scene route for mapping instead of walking')
    p.add_argument('--start-x',type=float);p.add_argument('--start-y',type=float)
    p.add_argument('--start-yaw',type=float)
    p.add_argument('--obstacle-x',type=float)
    p.add_argument('--obstacle-y',type=float)
    p.add_argument('--moving-obstacle', action='store_true', help='Start with the moving obstacle preset')
    p.add_argument('--fixed-obstacles', type=int, choices=range(4),
                   help='Number of fixed obstacle presets to place at startup')
    p.add_argument('--fixed-obstacle', type=float, nargs=2, action='append',
                   default=[], metavar=('X', 'Y'), help='Optional fixed obstacle, up to three')
    p.add_argument('--moving-to', type=float, nargs=2, metavar=('X', 'Y'),
                   help='Patrol endpoint for /g1/obstacle; repeats back and forth')
    p.add_argument('--moving-speed', type=float, default=.2, help='Patrol speed in m/s')
    args=p.parse_args()
    scene=scenes.load(args.scene)
    # A scene without an obstacle keeps the hidden block at its start; the launcher never shows it.
    for name,value in zip(('start_x','start_y','start_yaw','obstacle_x','obstacle_y'),
                          (*scene.start,*(scene.obstacle or scene.start[:2]))):
        if getattr(args,name) is None:setattr(args,name,value)
    if args.moving_obstacle:
        if args.moving_to is not None:
            p.error('--moving-obstacle and --moving-to are mutually exclusive')
        if not scene.moving_obstacle:
            p.error(f'scene {args.scene} has no moving obstacle')
        (args.obstacle_x, args.obstacle_y), args.moving_to = scene.moving_obstacle
    if args.fixed_obstacles is not None:
        if args.fixed_obstacle:
            p.error('--fixed-obstacles and --fixed-obstacle are mutually exclusive')
        args.fixed_obstacle = FIXED_OBSTACLE_PRESETS[:args.fixed_obstacles]
    if len(args.fixed_obstacle) > 3:
        p.error('at most three --fixed-obstacle options are supported')
    start = (args.obstacle_x, args.obstacle_y)
    coordinates = [start, *args.fixed_obstacle]
    if args.moving_to is not None:
        coordinates.append(args.moving_to)
        if tuple(args.moving_to) == start:
            p.error('--moving-to must differ from the obstacle start')
    if not all(math.isfinite(v) for xy in coordinates for v in xy):
        p.error('obstacle coordinates must be finite')
    if not math.isfinite(args.moving_speed) or args.moving_speed <= 0:
        p.error('--moving-speed must be positive and finite')
    cast=None
    if args.actors:
        if args.actors not in scene.actors:p.error(f'scene {args.scene} has casts: {", ".join(scene.actors) or "none"}')
        origin=scene_map.read_origin(args.map_dir) if args.map_dir else {'x':0.,'y':0.,'yaw':0.}
        cast=Cast(scene.actors[args.actors],origin)
    scene_path=OUT/f'scene-{args.domain}.xml'
    generate(scene,scene_path,args.fixed_obstacle,args.moving_to is not None,cast.movers if cast else ())
    rclpy.init(args=[])
    node=WalkingSim(args.domain,scene,scene_path,args.start_x,args.start_y,args.start_yaw,
                    args.obstacle_x,args.obstacle_y,
                    args.fixed_obstacle,args.moving_to,args.moving_speed,
                    show_moving=args.moving_obstacle, show_fixed=args.fixed_obstacles is not None,
                    gantry_route=gantry.Route(scene.route) if args.gantry else None,cast=cast)
    node.truth_objects=args.truth_objects
    recorder=None
    if args.record:
        from recorder import Recorder
        recorder=Recorder(scene_path,scene.floor,args.record,node.base,
                          scene_map.read_origin(args.map_dir) if args.map_dir else {'x':0.,'y':0.,'yaw':0.},
                          args.record_title)
        node.create_subscription(PlanMsg,'/plan',lambda m:recorder.set_plan(
            [(p.pose.position.x,p.pose.position.y) for p in m.poses]),1)
        from std_msgs.msg import String
        node.create_subscription(String,'/g1/nav_status',lambda m:recorder.set_status(m.data),10)
    viewer=None
    if not args.headless:
        import mujoco.viewer
        viewer=mujoco.viewer.launch_passive(node.model,node.data);viewer.cam.distance=9
        viewer.cam.lookat[:]=[(scene.floor[0]+scene.floor[1])/2,(scene.floor[2]+scene.floor[3])/2,1]
    start=time.monotonic();next_view=start
    # Share of real time the simulation keeps up with, reported once a second. The walking
    # controller runs on the wall clock, so results from a lagging simulation are not valid.
    pace_pub=node.create_publisher(Float32,'/g1_sim/realtime_ratio',10)
    pace_wall,pace_sim=start,node.data.time
    steps=0
    try:
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            node.step();steps+=1
            if steps%5==0:rclpy.spin_once(node,timeout_sec=0.)   # services and subscriptions, 100 times a second
            if recorder:recorder.step(node.data)
            now=time.monotonic()
            if now-pace_wall>=1.:
                pace_pub.publish(Float32(data=float((node.data.time-pace_sim)/(now-pace_wall))))
                pace_wall,pace_sim=now,node.data.time
            if node.reset_wall:
                start=time.monotonic()-node.data.time;node.reset_wall=False
                pace_wall,pace_sim=time.monotonic(),node.data.time
            if viewer and time.monotonic()>=next_view:viewer.sync();next_view=time.monotonic()+1/30
            time.sleep(max(0.,start+node.data.time-time.monotonic()))
    except KeyboardInterrupt:pass
    finally:
        if viewer:viewer.close()
        if recorder:recorder.close()
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
