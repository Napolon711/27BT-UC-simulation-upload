#!/usr/bin/env python3
"""2731 stairs demonstration: ROS goals/odom -> cmd_vel -> production bridge -> PTY.
No teleport, no changes to engine/terrain. Sentry model remains 2773.
"""
import sys,time,math,json,os
from pathlib import Path
os.environ.setdefault('ROS_DOMAIN_ID','185')
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
from arena_serial import ArenaSerial
from arena_ros_bridge import ARENA_ROOT,FrameMap,ReplayRecorder
sys.path.insert(0,str(ARENA_ROOT))
from rmuc_arena.engine import Match,DT,STATIC_FRAME_KEYS
from rmuc_arena import sdk
import rclpy
from geometry_msgs.msg import Twist,PoseStamped
from nav_msgs.msg import Odometry

out=Path(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
rclpy.init();node=rclpy.create_node('wheel_leg_step_demo')
vel=node.create_publisher(Twist,'/cmd_vel',10)
odom=node.create_publisher(Odometry,'/odom',10)
goalpub=node.create_publisher(PoseStamped,'/goal_pose',10)
goal=None
def on_goal(msg):
 global goal
 goal=(msg.pose.position.x,15-msg.pose.position.y)
node.create_subscription(PoseStamped,'/goal_pose',on_goal,10)
fmap=FrameMap('red');serial=ArenaSerial('red',out/'serial.log')
m=Match(seed=1,duration=420,map_name='rmuc2027');frame=m.snapshot()
static={k:frame[k] for k in STATIC_FRAME_KEYS if k in frame}
meta={'api_version':3,'seed':1,'duration':420,'dt':DT,'policy_interval':2,'season':'2027','map':'rmuc2027','match_mode':'standard','teams':{'red':{'name':'己方2731轮足登阶演示','mode':'team'},'blue':{'name':'静止对照','mode':'team'}}}
rec=ReplayRecorder(out/'replay.json',meta,static,hz=10,step_s=DT)
started=time.monotonic();phase=0;last_send=-1.;path=[]
try:
 while frame['time']<45:
  robot=next(r for r in frame['robots'] if r['id']=='red-3')
  if phase==0 and math.hypot(robot['x']-3.7,robot['y']-2.9)<.20:phase=1
  if phase==1 and robot['x']<2.15:phase=2
  if time.monotonic()-last_send>.5:
   g=PoseStamped();g.header.frame_id='map';g.pose.orientation.w=1.;g.pose.position.x=3.7 if phase==0 else 2.05;g.pose.position.y=12.1;goalpub.publish(g);last_send=time.monotonic()
  for _ in range(3):rclpy.spin_once(node,timeout_sec=0)
  o=Odometry();o.header.frame_id='map';o.pose.pose.position.x=robot['x'];o.pose.pose.position.y=15-robot['y'];o.pose.pose.orientation.w=1.;odom.publish(o)
  vx=vy=w=0.
  if goal is not None and phase<2:
   if phase==0:ux,uy=sdk.navigate(robot,goal,m.arena)
   else:ux,uy=-1.,max(-.35,min(.35,(2.9-robot['y'])*1.5))
   desired=math.atan2(uy,ux) if phase==0 else math.pi
   error=math.atan2(math.sin(desired-robot['heading']),math.cos(desired-robot['heading']))
   w=max(-3.,min(3.,3*error))
   speed=1.2 if phase==0 else 1.8
   vx,vy=ux*speed,uy*speed
  msg=Twist();msg.linear.x=vx;msg.linear.y=-vy;msg.angular.z=-w;vel.publish(msg)
  rclpy.spin_once(node,timeout_sec=.003);serial.pump()
  fx,fy,fw=serial.velocity()
  action={'move':[fx/4.3,-fy/4.3],'yaw_rate':-fw,'aim':robot['aim'],'fire':False,'brake':phase==2}
  frame=m.step({'red':{'3':action}});rec.maybe_add(frame)
  path.append({'time':frame['time'],'phase':phase,**{k:robot[k] for k in ('x','y','z','upright','tipped')}})
  if m.tick%100==0:print(path[-1],flush=True)
  target=started+m.tick*DT;delay=target-time.monotonic()
  if delay>0:time.sleep(delay)
  if phase==2 and len(path)>40 and all(x['phase']==2 for x in path[-40:]):break
finally:
 rec.close();m.close();serial.close();node.destroy_node();rclpy.shutdown()
 (out/'trajectory.json').write_text(json.dumps(path))
 (out/'result.json').write_text(json.dumps({'reached_top':phase==2,'final':path[-1],'min_upright':min(x['upright'] for x in path),'peak_z':max(x['z'] for x in path),'serial_rx':serial.rx_count},indent=2))
