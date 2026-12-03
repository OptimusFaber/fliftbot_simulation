#!/usr/bin/python3
"""Record both scans + independent GT. Passive unless --drive is explicit."""
import argparse,csv,json,math,struct,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

MAGIC=b'FLIFTLS1'
RECORD=struct.Struct('<BdfffffH')

def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
class Recorder(Node):
 def __init__(self,a):
  super().__init__('lower_lidar_benchmark_recorder');self.a=a;self.f=a.output.open('w',buffering=1) if a.output else None;self.binary=a.binary_output.open('wb',buffering=1024*1024) if a.binary_output else None;self.gt_file=a.gt_output.open('w',newline='',buffering=1) if a.gt_output else None;self.gt_writer=csv.writer(self.gt_file) if self.gt_file else None;self.counts={'gt':0,'left':0,'right':0};self.t0=None;self.t=0.;self.finished=False;self.wall=time.monotonic()
  if self.binary:self.binary.write(MAGIC)
  if self.gt_writer:self.gt_writer.writerow(['timestamp_sec','x_m','y_m','yaw_rad'])
  self.create_subscription(Odometry,'/odom',self.odom,100)
  for side in ['left','right']:self.create_subscription(LaserScan,f'/lidar_{side}/scan',lambda m,s=side:self.scan(m,s),qos_profile_sensor_data)
  self.pub=self.create_publisher(Twist,'/cmd_vel',10) if a.drive else None
  self.create_timer(.05,self.tick)
 def odom(self,m):
  t=stamp(m);p=m.pose.pose.position;q=m.pose.pose.orientation
  self.t=t
  if self.t0 is None:self.t0=t
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));pose=[p.x,p.y,yaw]
  if self.f:self.f.write(json.dumps(dict(kind='gt',t=t,pose=pose))+'\n')
  if self.gt_writer:self.gt_writer.writerow([f'{t:.9f}',f'{p.x:.9f}',f'{p.y:.9f}',f'{yaw:.12f}'])
  self.counts['gt']+=1
 def scan(self,m,s):
  t=stamp(m);ranges=np.asarray(m.ranges,dtype='<f4');ranges[~np.isfinite(ranges)]=np.nan
  if self.f:self.f.write(json.dumps(dict(kind=s,t=t,angle_min=m.angle_min,angle_max=m.angle_max,ranges=[float(v) if math.isfinite(v) else None for v in m.ranges]),allow_nan=False)+'\n')
  if self.binary:
   self.binary.write(RECORD.pack(0 if s=='left' else 1,t,float(m.angle_min),float(m.angle_increment),float(m.range_min),float(m.range_max),float(m.scan_time),len(ranges)))
   self.binary.write(ranges.tobytes())
   self.binary.flush()
  self.counts[s]+=1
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
 p=argparse.ArgumentParser(description=__doc__);g=p.add_mutually_exclusive_group(required=True);g.add_argument('--output',type=Path,help='legacy JSONL output');g.add_argument('--binary-output',type=Path,help='compact FLIFTLS1 scan binary');p.add_argument('--gt-output',type=Path);p.add_argument('--duration',type=float,default=42);p.add_argument('--wall-timeout',type=float,default=180);p.add_argument('--drive',action='store_true');p.add_argument('--scenario',choices=['short','long'],default='short');a=p.parse_args();target=a.output or a.binary_output;target.parent.mkdir(parents=True,exist_ok=True)
 if a.binary_output and not a.gt_output:p.error('--gt-output is required together with --binary-output')
 if a.gt_output:a.gt_output.parent.mkdir(parents=True,exist_ok=True)
 for path in (a.output,a.binary_output,a.gt_output):
  if path and path.exists():p.error(f'output exists; select a new recording path: {path}')
 rclpy.init();n=Recorder(a)
 try:
  while rclpy.ok() and not n.finished:rclpy.spin_once(n,timeout_sec=.1)
 except (KeyboardInterrupt,ExternalShutdownException):pass
 finally:
  if n.pub:
   n.pub.publish(Twist());rclpy.spin_once(n,timeout_sec=.05)
  if n.f:n.f.close()
  if n.binary:n.binary.flush();n.binary.close()
  if n.gt_file:n.gt_file.flush();n.gt_file.close()
  summary={'format':'fliftbot.lower_lidar_recording.v1','scan_binary':n.a.binary_output.name if n.a.binary_output else None,'gt_csv':n.a.gt_output.name if n.a.gt_output else None,'counts':n.counts}
  (target.parent/'lidar_recording_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
  n.destroy_node()
  if rclpy.ok():rclpy.shutdown()
 print(target,flush=True)
if __name__=='__main__':main()
