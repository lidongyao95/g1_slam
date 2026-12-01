#!/usr/bin/env python3
"""Send one Nav2 goal to the running simulation, optionally add an obstacle or cancel, and check the outcome."""
import json
import argparse
import math
import os
import sys
import time
from pathlib import Path
import rclpy
import rclpy.time
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String, Bool, Float32, Float32MultiArray
from std_srvs.srv import Trigger, SetBool
from visualization_msgs.msg import MarkerArray
from tf2_ros import Buffer, TransformListener

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'sim'))
from scene_map import read_origin,to_map
DOMAIN=os.environ.get('ROS_DOMAIN_ID','72')
STATUS_FILE=ROOT/f'.deps/g1-controller/status-{DOMAIN}.txt'
ARRIVAL_TOLERANCE=.8   # the planner may move a blocked goal by 0.5 m and the goal checker allows 0.25 m

def distance_from_goal(truth_xy,goal_xy,origin):
 """How far the robot really is from the goal: its true place (scene) against the goal (map)."""
 x,y,_=to_map(origin,*truth_xy)
 return math.hypot(x-goal_xy[0],y-goal_xy[1])

class Probe(Node):
 def __init__(self):
  super().__init__('g1_nav_goal_probe',parameter_overrides=[
   Parameter('use_sim_time',Parameter.Type.BOOL,True)])
  self.mode=self.create_publisher(String,'/g1/controller_mode',10)
  self.enable=self.create_publisher(Bool,'/g1/nav_enable',10)
  self.manual=self.create_publisher(Twist,'/cmd_vel',10)
  self.tf_buffer=Buffer()
  self.tf_listener=TransformListener(self.tf_buffer,self,spin_thread=False)
  self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
  self.release=self.create_client(Trigger,'/g1/release')
  self.obstacle=self.create_client(SetBool,'/g1/obstacle')
  self.actors=self.create_client(Trigger,'/g1/actors_start')
  self.truth=None;self.odom=None;self.conf=0.;self.ready=False;self.commands=[];self.trace=[]
  self.obstacle_active=False;self.obstacle_xy=None;self.min_obstacle_distance=None
  self.plan_updates=0;self.lowest=None
  self.create_subscription(PoseStamped,'/g1_sim/ground_truth',self.on_truth,10)
  self.create_subscription(Odometry,'/odom',lambda m:setattr(self,'odom',m),10)
  self.create_subscription(Float32,'/localization_3d_confidence',lambda m:setattr(self,'conf',m.data),10)
  self.create_subscription(Bool,'/g1/nav_ready',lambda m:setattr(self,'ready',m.data),10)
  self.create_subscription(Twist,'/cmd_vel_nav',lambda m:self.commands.append([time.time(),m.linear.x,m.angular.z,m.linear.y]),10)
  self.create_subscription(Bool,'/g1/obstacle_active',lambda m:setattr(self,'obstacle_active',m.data),10)
  self.create_subscription(PoseStamped,'/g1/obstacle_pose',self.on_obstacle,10)
  self.create_subscription(RosPath,'/plan',self.on_plan,10)
  self.min_clearance=None;self.contacts=0;self.contacts_at_start=None;self.clearances=[];self.closest=None
  self.create_subscription(Float32MultiArray,'/g1_sim/clearance',self.on_clearance,10)
  self.pace=[]
  # What the detector called each person and each other thing: {person|obstacle: {person|obstacle|not seen: count}}.
  self.truth_objects=[];self.naming={};self.restless={};self.people_gap=100.
  self.create_subscription(MarkerArray,'/g1_sim/objects',lambda m:setattr(self,'truth_objects',m.markers),10)
  self.create_subscription(MarkerArray,'/g1/objects',self.on_objects,10)
  self.guard={}   # how often the proximity reflex stepped in, by what it said it was doing
  self.create_subscription(String,'/g1/guard_status',lambda m:self.guard.__setitem__(m.data,self.guard.get(m.data,0)+1),50)
  self.create_subscription(Float32,'/g1_sim/realtime_ratio',lambda m:self.pace.append(m.data),10)
 def on_objects(self,m):
  if not self.trace or self.trace[-1][8] is None:return
  x,y=self.trace[-1][8:10]
  for truth in self.truth_objects:
   tx,ty=truth.pose.position.x,truth.pose.position.y
   if math.hypot(tx-x,ty-y)>5.:continue      # only things near enough to be seen well
   near=[d for d in m.markers if math.hypot(d.pose.position.x-tx,d.pose.position.y-ty)<.5]
   called=min(near,key=lambda d:math.hypot(d.pose.position.x-tx,d.pose.position.y-ty)).ns if near else 'not seen'
   if near and min(near,key=lambda d:math.hypot(d.pose.position.x-tx,d.pose.position.y-ty)).text.replace('.','').isdigit():
    best=min(near,key=lambda d:math.hypot(d.pose.position.x-tx,d.pose.position.y-ty))
    r=math.hypot(tx-x,ty-y);bucket='0-3 m' if r<3 else '3-6 m' if r<6 else '6+ m'
    past=next((row for row in reversed(self.trace) if row[8] is not None and self.trace[-1][0]-row[0]>4.),None)
    bucket=('robot still, ' if past and math.hypot(past[8]-x,past[9]-y)<.05 else 'robot walking, ')+bucket
    self.restless.setdefault(truth.ns,{}).setdefault(bucket,[]).append(float(best.text))
   counts=self.naming.setdefault(truth.ns,{})
   counts[called]=counts.get(called,0)+1
 def on_clearance(self,m):
  gap,contacts=m.data[0],int(m.data[1])
  if len(m.data)>=4:
   # People made to stand and wait for the robot, and the gap to the nearest person.
   self.people_waited=m.data[2]
   if self.contacts_at_start is not None:self.people_gap=min(self.people_gap,m.data[3])
  if self.contacts_at_start is None:
   self.waited_at_start=getattr(self,'people_waited',0.);return
  self.min_clearance=gap if self.min_clearance is None else min(self.min_clearance,gap)
  self.clearances.append(gap)
  if self.truth and (self.closest is None or gap<self.closest[2]):
   # Where the robot came closest, in the localized map frame when known.
   at=self.trace[-1][8:10] if self.trace and self.trace[-1][8] is not None else [self.truth.pose.position.x,self.truth.pose.position.y]
   self.closest=[at[0],at[1],gap]
  self.contacts=contacts-self.contacts_at_start
 def start_clearance(self):
  latest=[]
  sub=self.create_subscription(Float32MultiArray,'/g1_sim/clearance',lambda m:latest.append(int(m.data[1])),10)
  self.spin_until(lambda:bool(latest),2)
  self.destroy_subscription(sub)
  self.contacts_at_start=latest[-1] if latest else 0
 def on_obstacle(self,m):
  self.obstacle_xy=[float(m.pose.position.x),float(m.pose.position.y)]
 def on_plan(self,m):
  self.plan_updates+=1
 def on_truth(self,m):
  self.truth=m
  global_xy=[None,None]
  try:
   tf=self.tf_buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
   global_xy=[tf.transform.translation.x,tf.transform.translation.y]
  except Exception:
   pass
  self.lowest=m.pose.position.z if self.lowest is None else min(self.lowest,m.pose.position.z)
  if self.odom:self.trace.append([time.time(),m.pose.position.x,m.pose.position.y,m.pose.position.z,
                                  self.odom.pose.pose.position.x,self.odom.pose.pose.position.y,self.conf,self.ready,
                                  global_xy[0],global_xy[1]])
  if self.obstacle_active and self.obstacle_xy:
   distance=math.hypot(m.pose.position.x-self.obstacle_xy[0],
                       m.pose.position.y-self.obstacle_xy[1])
   self.min_obstacle_distance=(distance if self.min_obstacle_distance is None
                               else min(self.min_obstacle_distance,distance))
 def spin_until(self,pred,timeout):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   rclpy.spin_once(self,timeout_sec=.05)
   if pred():return True
  return False
 def set_mode(self,name):
  m=String();m.data=name;self.mode.publish(m)
 def set_nav(self,enabled):
  m=Bool();m.data=enabled;self.enable.publish(m)
 def set_mode_until(self,name,expected,timeout):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   self.set_mode(name)
   rclpy.spin_once(self,timeout_sec=.05)
   if self.controller_mode()==expected:return True
  return False
 def set_nav_until(self,enabled,predicate,timeout):
  end=time.monotonic()+timeout
  while time.monotonic()<end:
   self.set_nav(enabled)
   rclpy.spin_once(self,timeout_sec=.05)
   if predicate():return True
  return False
 def set_obstacle(self,enabled):
  if not self.obstacle.wait_for_service(timeout_sec=3):
   return False
  request=SetBool.Request();request.data=enabled
  future=self.obstacle.call_async(request)
  if not self.spin_until(lambda:future.done(),3):return False
  return bool(future.result().success)
 def controller_mode(self):
  try:return int(STATUS_FILE.read_text().split()[1])
  except (OSError,IndexError,ValueError):return -1

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--x',type=float,default=1.5)
 parser.add_argument('--y',type=float,default=0.);parser.add_argument('--timeout',type=float,default=45.)
 parser.add_argument('--yaw',type=float,default=0.)
 parser.add_argument('--cancel-after',type=float,default=None)
 parser.add_argument('--obstacle-after',type=float,default=None)
 parser.add_argument('--obstacle-clear-after',type=float,default=None)
 parser.add_argument('--keep-nav',action='store_true')
 parser.add_argument('--map-dir',help='map folder; its origin.json places the map in the scene')
 parser.add_argument('--output',default=str(ROOT/'sim/generated/nav_goal_validation.json'))
 args=parser.parse_args();rclpy.init(args=[]);n=Probe();result={'goal':[args.x,args.y,args.yaw]}
 try:
  assert n.spin_until(lambda:n.truth and n.odom and n.conf>=.6,10),'localization unavailable'
  if n.controller_mode()!=3:
   assert n.set_mode_until('stand',2,5),'stand transition unavailable'
   n.spin_until(lambda:False,3)
   assert n.set_mode_until('velocity',3,5),'walking policy unavailable'
   n.spin_until(lambda:False,1)
  assert n.release.wait_for_service(timeout_sec=3),'release service unavailable'
  f=n.release.call_async(Trigger.Request())
  assert n.spin_until(lambda:f.done(),3) and f.result().success,'release failed'
  assert n.set_nav_until(True,lambda:n.ready,5),'navigation gate not ready'
  assert n.action.wait_for_server(timeout_sec=5),'Nav2 action unavailable'
  g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg()
  g.pose.pose.position.x=args.x;g.pose.pose.position.y=args.y
  g.pose.pose.orientation.z=math.sin(args.yaw/2);g.pose.pose.orientation.w=math.cos(args.yaw/2)
  n.start_clearance()
  if n.actors.wait_for_service(timeout_sec=1.):n.actors.call_async(Trigger.Request())   # scripted people start now
  # The reply to a goal request is occasionally lost just after the servers come up; ask again.
  for attempt in range(3):
   sent=n.action.send_goal_async(g);started=len(n.trace);n.pace=[]
   if n.spin_until(lambda:sent.done(),5):break
  assert sent.done(),'goal send timeout'
  handle=sent.result();assert handle.accepted,'goal rejected'
  res=handle.get_result_async()
  if args.obstacle_after is not None:
   n.spin_until(lambda:False,args.obstacle_after)
   result['obstacle_added']=n.set_obstacle(True)
   result['obstacle_added_after_s']=args.obstacle_after
   if args.obstacle_clear_after is not None:
    n.spin_until(lambda:False,args.obstacle_clear_after)
    result['obstacle_removed']=n.set_obstacle(False)
  if args.cancel_after is not None:
   n.spin_until(lambda:False,args.cancel_after)
   canceled=handle.cancel_goal_async()
   assert n.spin_until(lambda:canceled.done(),5),'cancel request timeout'
  if not n.spin_until(lambda:res.done(),args.timeout):
   result['timeout']=True
   canceled=handle.cancel_goal_async()
   n.spin_until(lambda:canceled.done(),5)
   n.spin_until(lambda:res.done(),5)
  assert res.done(),'navigation result unavailable after cancel'
  result['goal_status']=res.result().status
  result['goal_succeeded']=res.result().status==GoalStatus.STATUS_SUCCEEDED
  walked=n.trace[started:]
  if len(walked)>1:
   result['duration_s']=round(walked[-1][0]-walked[0][0],1)
   result['distance_m']=round(sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(walked,walked[1:])),2)
   result['mean_speed_mps']=round(result['distance_m']/max(result['duration_s'],1e-6),2)
  result['command_count']=len(n.commands)
  result['nonzero_commands']=sum(abs(x[1])+abs(x[2])+abs(x[3])>.01 for x in n.commands)
  if args.cancel_after is not None:
   n.spin_until(lambda:False,2.)
  result['trace']=n.trace
  result['commands']=n.commands
  print(json.dumps({k:v for k,v in result.items() if k not in ('trace','commands')}))
 finally:
  if n.obstacle_active:result['obstacle_removed']=n.set_obstacle(False)
  if not args.keep_nav:n.set_nav_until(False,lambda:not n.ready,.5)
  n.manual.publish(Twist())
  n.spin_until(lambda:False,.5)
  result['trace']=n.trace
  result['commands']=n.commands
  result['final_confidence']=n.conf
  result['final_ready']=n.ready
  result['controller_mode']=n.controller_mode()
  result['plan_updates']=n.plan_updates
  result['min_obstacle_distance_m']=n.min_obstacle_distance
  result['min_clearance_m']=round(n.min_clearance,3) if n.min_clearance is not None else None
  if n.people_gap<100:
   result['closest_person_m']=round(n.people_gap,3)
   result['people_waited_s']=round(getattr(n,'people_waited',0.)-getattr(n,'waited_at_start',0.),1)
  result['contact_steps']=n.contacts
  result['closest_at']=n.closest
  result['guard_commands']=n.guard
  if n.naming:result['naming']=n.naming
  if n.restless:result['restless']={k:{b:[round(sorted(v)[len(v)//10],3),round(sorted(v)[len(v)//2],3),round(sorted(v)[9*len(v)//10],3),len(v)] for b,v in d.items()} for k,d in n.restless.items()}
  # A brush is a touch of at most 0.2 s (10 checks at 50 a second) that the robot walks on from.
  fell=n.lowest is not None and n.lowest<.55
  result['fell']=fell
  result['contact']='fell' if fell else 'none' if not n.contacts else 'brush' if n.contacts<=10 else 'collision'
  if n.pace:
   # One slow second happens when another program starts; a slow tenth of the run does not.
   result['realtime_ratio_low']=round(sorted(n.pace)[len(n.pace)//10],2)
  if n.clearances:result['median_clearance_m']=round(sorted(n.clearances)[len(n.clearances)//2],3)
  forward=sorted(abs(c[1]) for c in n.commands)
  if forward:
   result['command_speed_median_mps']=round(forward[len(forward)//2],2)
   result['command_speed_max_mps']=round(forward[-1],2)
  # The simulator reports the true position in scene coordinates; the map's origin is where
  # mapping began, so the true position is moved into the map before the two are compared.
  origin=read_origin(args.map_dir) if args.map_dir else {'x':0.,'y':0.,'yaw':0.}
  global_samples=[]
  for sample in n.trace:
   if len(sample)>=10 and sample[8] is not None:
    global_samples.append((sample[1],sample[2],sample[8],sample[9]))
  if global_samples:
   global_errors=[math.hypot(mx-ex,my-ey) for (ex,ey,_),mx,my in
                  ((to_map(origin,tx,ty),mx,my) for tx,ty,mx,my in global_samples)]
   final=global_samples[-1]
   result['final_truth_xy']=[final[0],final[1]]
   result['final_map_xy']=[final[2],final[3]]
   result['final_map_error_xy_m']=global_errors[-1]
   result['max_map_error_xy_m']=max(global_errors)
   result['final_goal_distance_m']=distance_from_goal(final[:2],(args.x,args.y),origin)
  Path(args.output).write_text(json.dumps(result))
  n.destroy_node();rclpy.try_shutdown()
 expected=GoalStatus.STATUS_CANCELED if args.cancel_after is not None else GoalStatus.STATUS_SUCCEEDED
 problems=[]
 if result.get('goal_status')!=expected or result.get('timeout'):
  problems.append(f"goal status {result.get('goal_status')}, expected {expected}")
 # Navigation saying "reached" is not enough: once it said so after 1 s, 5.3 m short of the goal.
 elif expected==GoalStatus.STATUS_SUCCEEDED and result.get('final_goal_distance_m',0.)>ARRIVAL_TOLERANCE:
  problems.append(f"navigation reported the goal reached, but the robot is {result['final_goal_distance_m']:.2f} m from it")
 if args.obstacle_after is not None and not result.get('obstacle_added'):problems.append('obstacle was not added')
 if args.obstacle_clear_after is not None and not result.get('obstacle_removed'):problems.append('obstacle was not removed')
 if result.get('realtime_ratio_low',1.)<.9:
  problems.append(f"simulation ran at {result['realtime_ratio_low']} of real time; the machine is overloaded and this run is not valid")
 if result.get('contact')=='fell':problems.append('the robot fell')
 if result.get('contact')=='collision':
  problems.append(f"robot pressed against an obstacle for {result['contact_steps']/50:.1f} s")
 if problems:raise SystemExit('; '.join(problems))
 print(f"goal status {expected}, {result['nonzero_commands']} velocity commands, {result['plan_updates']} plan updates, "
       f"closest approach {result['min_clearance_m']} m, contact: {result.get('contact')}")
if __name__=='__main__':main()
