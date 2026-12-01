#!/usr/bin/python3
"""Record diverse BS routes. GT controls the test driver, never the estimators."""
import argparse,json,math,os,subprocess,time
from pathlib import Path
from types import SimpleNamespace
import rclpy
from geometry_msgs.msg import Twist
from record import Recorder
from rclpy.signals import SignalHandlerOptions

def wrap(a):return math.atan2(math.sin(a),math.cos(a))
ROUTES=[
 dict(name='01_equipment_passage',start=[5.,6.5,0.],goals=[[25.,6.5],[5.,6.5]],reverse_after=1,speed=.6),
 dict(name='02_central_aisle',start=[36.,10.5,0.],goals=[[58.,10.5],[36.,10.5]],reverse_after=1,speed=.6),
 dict(name='03_north_repetition',start=[45.,27.4,0.],goals=[[70.,27.4],[45.,27.4]],reverse_after=1,speed=.6),
 dict(name='04_rectangle',start=[23.,9.,0.],goals=[[26.,9.],[26.,17.],[23.,17.],[23.,9.]],speed=.5),
 dict(name='05_zigzag',start=[35.,10.4,0.],goals=[[40.,10.8],[45.,10.1],[50.,10.8],[55.,10.4],[50.,10.8],[45.,10.1],[40.,10.8],[35.,10.4]],reverse_after=4,speed=.55),
 dict(name='06_full_rotations',start=[26.,10.,0.],rotations=[2*math.pi,-2*math.pi],speed=.4),
]
class Driver(Recorder):
 def __init__(self,path,route):
  self.route=route;self.pose=None;self.accum_yaw=0.;self.prev_yaw=None;self.index=0;self.phase='turn';self.rotation_origin=None;self.stop_until=0.;self.end_time=None;self.status='running';self.progress=[];self.motion_watch=[]
  args=SimpleNamespace(output=path,duration=260.,wall_timeout=650.,drive=False,scenario='short')
  super().__init__(args);self.pub=self.create_publisher(Twist,'/cmd_vel',10)
 def odom(self,msg):
  super().odom(msg);p=msg.pose.pose.position;q=msg.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  if self.prev_yaw is not None:self.accum_yaw+=wrap(yaw-self.prev_yaw)
  self.prev_yaw=yaw;self.pose=(p.x,p.y,yaw)
 def tick(self):
  if self.finished or self.pub is None or self.pose is None:return
  elapsed=self.t-self.t0
  cmd=Twist();v,steer=0.,0.
  if elapsed>=3. and self.t>=self.stop_until:
   if self.route.get('rotations'):
    targets=self.route['rotations']
    if self.index<len(targets):
     if self.rotation_origin is None:self.rotation_origin=self.accum_yaw
     error=targets[self.index]-(self.accum_yaw-self.rotation_origin)
     if abs(error)<.06:
      self.progress.append(dict(t=elapsed,event='rotation_reached',index=self.index,pose=self.pose));self.index+=1;self.rotation_origin=None;self.stop_until=self.t+1.
     else:v=.4;steer=math.copysign(math.pi/2,error)
   else:
    goals=self.route['goals']
    if self.index<len(goals):
     x,y,yaw=self.pose;gx,gy=goals[self.index];dx,dy=gx-x,gy-y;distance=math.hypot(dx,dy);reverse=self.index>=self.route.get('reverse_after',100000);error=wrap(math.atan2(dy,dx)+(math.pi if reverse else 0)-yaw)
     if distance<.25:
      self.progress.append(dict(t=elapsed,event='waypoint_reached',index=self.index,pose=self.pose));self.index+=1;self.phase='turn';self.stop_until=self.t+.8
     elif self.phase=='turn':
      if abs(error)<.06:self.phase='drive';self.stop_until=self.t+.4
      else:v=.4;steer=math.copysign(math.pi/2,error)
     else:
      if abs(error)>.6:self.phase='turn'
      else:v=min(self.route['speed'],max(.4,distance*.8));steer=max(-.65,min(.65,3*error*(-1 if reverse else 1)));v*=(-1 if reverse else 1)
   count=len(self.route.get('rotations',self.route.get('goals',[])))
   if self.index>=count:
    if self.end_time is None:self.end_time=self.t+3.
    if self.t>=self.end_time:self.status='complete';self.finished=True
  cmd.linear.x=float(v);cmd.angular.z=float(steer);self.pub.publish(cmd)
  if abs(v)>.01:
   self.motion_watch.append((self.t,*self.pose));self.motion_watch=[r for r in self.motion_watch if r[0]>=self.t-8]
   if len(self.motion_watch)>10 and self.motion_watch[-1][0]-self.motion_watch[0][0]>7.8:
    old=self.motion_watch[0];moved=math.hypot(self.pose[0]-old[1],self.pose[1]-old[2]);turned=abs(wrap(self.pose[2]-old[3]))
    if moved<.03 and turned<.02:self.status='stalled';self.finished=True
  else:self.motion_watch=[]
  if elapsed>self.a.duration or time.monotonic()-self.wall>self.a.wall_timeout:self.status='timeout';self.finished=True

def teleport(start):
 x,y,yaw=start;request='name: "flifltbot", position {x: %s, y: %s, z: 0.0}, orientation {z: %s, w: %s}' % (x,y,math.sin(yaw/2),math.cos(yaw/2))
 env=dict(os.environ,IGN_PARTITION=os.environ.get('IGN_PARTITION','flifltbot'),IGN_IP='127.0.0.1')
 r=subprocess.run(['ign','service','-s','/world/bs/set_pose','--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean','--timeout','5000','--req',request],env=env,capture_output=True,text=True,timeout=8)
 if r.returncode or 'true' not in r.stdout:raise RuntimeError(f'teleport failed: {r.stdout} {r.stderr}')

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--routes',nargs='*');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
 try:
  for route in ROUTES:
   if a.routes and route['name'] not in a.routes:continue
   out=a.output/route['name'];out.mkdir(exist_ok=True)
   if (out/'raw.jsonl').exists():raise RuntimeError(f'already exists: {out}')
   teleport(route['start']);n=Driver(out/'raw.jsonl',route);print('START',route['name'],flush=True)
   try:
    while rclpy.ok() and not n.finished:rclpy.spin_once(n,timeout_sec=.1)
   finally:
    n.pub.publish(Twist());rclpy.spin_once(n,timeout_sec=.1);n.f.close();meta=dict(route=route,status=n.status,elapsed_sim_s=n.t-(n.t0 or n.t),progress=n.progress,final_pose=n.pose,driver_uses_gt=True,estimators_use_gt=False)
    (out/'route.json').write_text(json.dumps(meta,indent=2));n.destroy_node()
   # Trim spawn settling for all estimators, retaining the original capture.
   rows=[json.loads(s) for s in (out/'raw.jsonl').read_text().splitlines()];t0=next(r['t'] for r in rows if r['kind']=='gt')+3.
   with (out/'run.jsonl').open('w') as f:
    for r in rows:
     if r['t']>=t0:f.write(json.dumps(r)+'\n')
   print('DONE',route['name'],meta['status'],round(meta['elapsed_sim_s'],1),flush=True)
 except KeyboardInterrupt:pass
 finally:
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
