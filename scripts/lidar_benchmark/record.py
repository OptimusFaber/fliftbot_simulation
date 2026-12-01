#!/usr/bin/python3
"""Record both scans + independent GT. Passive unless --drive is explicit."""
import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
class Recorder(Node):
 def __init__(self,a):
  super().__init__('lower_lidar_benchmark_recorder');self.a=a;self.f=a.output.open('w',buffering=1);self.t0=None;self.t=0.;self.finished=False;self.wall=time.monotonic()
  self.create_subscription(Odometry,'/odom',self.odom,100)
  for side in ['left','right']:self.create_subscription(LaserScan,f'/lidar_{side}/scan',lambda m,s=side:self.scan(m,s),100)
  self.pub=self.create_publisher(Twist,'/cmd_vel',10) if a.drive else None
  self.create_timer(.05,self.tick)
 def odom(self,m):
  t=stamp(m);p=m.pose.pose.position;q=m.pose.pose.orientation
  self.t=t
  if self.t0 is None:self.t0=t
  self.f.write(json.dumps(dict(kind='gt',t=t,pose=[p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]))+'\n')
 def scan(self,m,s):
  self.f.write(json.dumps(dict(kind=s,t=stamp(m),angle_min=m.angle_min,angle_max=m.angle_max,ranges=[float(v) if math.isfinite(v) else None for v in m.ranges]),allow_nan=False)+'\n')
 def tick(self):
  if self.finished:return
  elapsed=0. if self.t0 is None else self.t-self.t0
  if self.pub:
   # Straight, reverse, pivot, reverse pivot, diagonal arc, stop.
   v,w=0.,0.
   segments = ([(3,9,.35,0),(11,21,.30,math.pi/2),(23,38,.35,0),(40,55,-.35,0),(57,67,-.30,math.pi/2),(69,75,-.35,0)] if self.a.scenario == 'long' else [(3,6,.35,0),(8,11,-.35,0),(13,20,.25,math.pi/2),(22,29,-.25,math.pi/2),(31,34,.3,.45),(36,39,-.3,.45)])
   for start,end,speed,steer in segments:
    if start<=elapsed<end:v,w=speed,steer
   cmd=Twist();cmd.linear.x=float(v);cmd.angular.z=float(w);self.pub.publish(cmd)
  if (self.a.duration>0 and elapsed>=self.a.duration) or (self.a.wall_timeout>0 and time.monotonic()-self.wall>self.a.wall_timeout):
   self.finished=True

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=42);p.add_argument('--wall-timeout',type=float,default=180);p.add_argument('--drive',action='store_true');p.add_argument('--scenario',choices=['short','long'],default='short');a=p.parse_args();a.output.parent.mkdir(parents=True,exist_ok=True)
 if a.output.exists():p.error('output exists; select a new recording path')
 rclpy.init();n=Recorder(a)
 try:
  while rclpy.ok() and not n.finished:rclpy.spin_once(n,timeout_sec=.1)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  if n.pub:
   n.pub.publish(Twist());rclpy.spin_once(n,timeout_sec=.05)
  n.f.close();n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
 print(a.output,flush=True)
if __name__=='__main__':main()
