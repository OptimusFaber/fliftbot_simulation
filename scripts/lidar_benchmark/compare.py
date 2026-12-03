#!/usr/bin/python3
"""Offline benchmark: same synchronized scan pairs, timestamp-interpolated GT.
ICP is our point-to-line implementation, not a claim to be the CSM package.
RF2O left/right use archived MAPIR code; dual is experimental equal-weight
fusion of body-frame SE(2) increments, not an independent observation.
"""
import argparse,csv,hashlib,json,math,struct,subprocess,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from scipy.spatial import cKDTree
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'fliftbot_data_collect'))
from live_mapping import LiveState,RoughLidarMapper

def rot(a):return np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
def compose(a,b):return np.r_[a[:2]+rot(a[2])@b[:2],wrap(a[2]+b[2])]
def relative(a,b):return np.r_[rot(-a[2])@(b[:2]-a[:2]),wrap(b[2]-a[2])]
def wheel_path(path,ts):
 rows=[]
 with path.open(newline='') as stream:
  for row in csv.DictReader(stream):
   rows.append((float(row['timestamp_sec']),float(row['linear_velocity_m_per_s']),float(row['wheel_angle_rad'])))
 wheel=np.array(rows)
 if len(wheel)<2 or wheel[0,0]>ts[0]+.15 or wheel[-1,0]<ts[-1]-.15:
  raise ValueError('Wheel recording does not cover the complete paired scan interval')
 # The hardware CSV convention is speed at the drive wheel, with negative
 # speed moving the chassis in +X.  Angle zero is straight, +/-pi/2 is lateral.
 # Hold each measured sample until the next one; integrate at sample boundaries.
 times=np.unique(np.r_[ts,wheel[(wheel[:,0]>ts[0])&(wheel[:,0]<ts[-1]),0]])
 poses=[];pose=np.zeros(3);previous=times[0];j=max(0,np.searchsorted(wheel[:,0],previous,side='right')-1)
 for t in times:
  if t>previous:
   speed,angle=wheel[j,1:];dt=t-previous;vx=-speed*math.cos(angle);wz=-speed*math.sin(angle)/1.410
   theta=wz*dt
   delta=np.array([vx*dt,0.,theta]) if abs(wz)<1e-10 else np.array([vx*math.sin(theta)/wz,vx*(1-math.cos(theta))/wz,theta])
   pose=compose(pose,delta)
  while j+1<len(wheel) and wheel[j+1,0]<=t:j+=1
  if t in ts:poses.append(pose.copy())
  previous=t
 return np.array(poses)
def cloud(scan,side):
 ranges=np.array([np.nan if r is None else r for r in scan['ranges']]);angles=np.linspace(scan['angle_min'],scan['angle_max'],len(ranges));valid=np.isfinite(ranges)&(ranges>.12)&(ranges<10)
 p=np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid])]
 p=p@rot(.785398 if side=='left' else -.785398).T+[1.63,.37 if side=='left' else -.37]
 # Actual chassis footprint; retain environment returns outside the body.
 inside=((p[:,0]>.97)&(p[:,0]<1.81)&(abs(p[:,1])<.46))|((p[:,0]>-.2)&(p[:,0]<.98)&(abs(p[:,1])>.10)&(abs(p[:,1])<.28))
 return p[~inside]
def downsample(p,size=.04):
 if not len(p):return p
 _,ids=np.unique(np.floor(p/size).astype(int),axis=0,return_index=True);return p[np.sort(ids)]
class ICP:
 def __init__(self,history):self.history=history;self.frames=[];self.pose=np.zeros(3);self.last=np.zeros(3)
 def step(self,p):
  if not self.frames:self.frames=[(p.copy(),self.pose.copy())];return self.pose.copy(),0.,1.,False
  reference=downsample(np.concatenate([q@rot(a[2]).T+a[:2] for q,a in self.frames]))
  tree=cKDTree(reference);_,idx=tree.query(reference,k=min(6,len(reference)));neighbors=reference[idx];center=neighbors.mean(axis=1);centered=neighbors-center[:,None,:];cov=np.einsum('nki,nkj->nij',centered,centered)/neighbors.shape[1];evec,eig=None,None
  vals,vecs=np.linalg.eigh(cov);normals=vecs[:,:,0];linear=vals[:,1]>4*vals[:,0]+1e-6
  pose=compose(self.pose,self.last);old=self.pose.copy();quality=0.;rmse=float('nan');degenerate=False
  for _ in range(20):
   rp=p@rot(pose[2]).T;world=rp+pose[:2];distance,ids=tree.query(world);good=(distance<.35)&linear[ids]
   if good.sum()<30:degenerate=True;pose=old.copy();break
   n=normals[ids[good]];q=world[good];v=rp[good];res=np.sum(n*(q-reference[ids[good]]),axis=1);J=np.c_[n,-n[:,0]*v[:,1]+n[:,1]*v[:,0]]
   weights=np.minimum(1.,.05/np.maximum(abs(res),1e-8));H=J.T@(weights[:,None]*J);g=J.T@(weights*res)
   ev=np.linalg.eigvalsh(H);degenerate=bool(ev[0]<1e-4*max(ev[-1],1))
   delta=np.linalg.lstsq(H+np.eye(3)*1e-6,-g,rcond=None)[0];pose+=delta;pose[2]=wrap(pose[2]);quality=float(good.mean());rmse=float(np.sqrt(np.mean(res**2)))
   if np.linalg.norm(delta)<1e-5:break
  increment=relative(old,pose)
  if not np.isfinite(pose).all() or np.linalg.norm(increment[:2])>.5 or abs(increment[2])>.4:pose=old;degenerate=True
  self.last=relative(old,pose);self.pose=pose
  self.frames.append((p.copy(),pose.copy()));self.frames=self.frames[-self.history:]
  return pose.copy(),rmse,quality,degenerate

def load(path):
 if path.suffix=='.bin':
  rows=[];record=struct.Struct('<BdfffffH')
  with path.open('rb') as stream:
   if stream.read(8)!=b'FLIFTLS1':raise ValueError(f'Bad lidar binary magic in {path}')
   while True:
    header=stream.read(record.size)
    if not header:break
    if len(header)!=record.size:raise ValueError('Truncated lidar binary header')
    side,t,amin,ainc,rmin,rmax,scan_time,n=record.unpack(header)
    if side not in (0,1):raise ValueError(f'Unknown lidar id {side} in {path}')
    raw=stream.read(4*n)
    if len(raw)!=4*n:raise ValueError('Truncated lidar binary ranges')
    ranges=np.frombuffer(raw,dtype='<f4').astype(float);ranges[~np.isfinite(ranges)]=np.nan
    rows.append(dict(kind='left' if side==0 else 'right',t=t,angle_min=amin,angle_max=amin+ainc*(n-1),ranges=[float(v) if np.isfinite(v) else None for v in ranges]))
  with (path.parent/'gt_trajectory.csv').open(newline='') as stream:
   gt=np.array([[float(r['timestamp_sec']),float(r['x_m']),float(r['y_m']),float(r['yaw_rad'])] for r in csv.DictReader(stream)])
 else:
  rows=[json.loads(x) for x in path.read_text().splitlines()];gt=np.array([[r['t'],*r['pose']] for r in rows if r['kind']=='gt'])
 gt=gt[np.argsort(gt[:,0])];gt[:,3]=np.unwrap(gt[:,3])
 l=[r for r in rows if r['kind']=='left'];r=[r for r in rows if r['kind']=='right'];pairs=[];j=0
 for left in l:
  while j<len(r) and r[j]['t']<left['t']-.002:j+=1
  if j<len(r) and abs(r[j]['t']-left['t'])<=.002:
   if gt[0,0]<=left['t']<=gt[-1,0]:pairs.append((left,r[j]))
   j+=1
 return pairs,gt

def rf2o(binary,pairs,out):
 result={};elapsed={}
 for side,k,y,yaw in [('left',0,.37,.785398),('right',1,-.37,-.785398)]:
  source=out/f'rf2o_{side}_input.txt';dest=out/f'rf2o_{side}.csv'
  with source.open('w') as f:
   for pair in pairs:
    scan=pair[k];ranges=[]
    for i,v in enumerate(scan['ranges']):
     if v is None or v<.12 or v>10:ranges.append(0.);continue
     angle=scan['angle_min']+i*(scan['angle_max']-scan['angle_min'])/(len(scan['ranges'])-1);pt=np.array([v*math.cos(angle),v*math.sin(angle)])@rot(yaw).T+[1.63,y]
     inside=(.97<pt[0]<1.81 and abs(pt[1])<.46)or(-.2<pt[0]<.98 and .10<abs(pt[1])<.28)
     ranges.append(0. if inside else v)
    f.write(' '.join(map(str,[scan['t'],1.63,y,yaw,scan['angle_min'],scan['angle_max'],len(ranges),*ranges]))+'\n')
  start=time.perf_counter()
  with (out/f'rf2o_{side}.log').open('w') as log:subprocess.run([str(binary),str(source),str(dest)],stdout=log,stderr=subprocess.STDOUT,check=True)
  elapsed[f'rf2o_{side}']=time.perf_counter()-start
  arr=np.genfromtxt(dest,delimiter=',',skip_header=1)[:,1:];arr=np.array([relative(arr[0],p) for p in arr]);result[f'rf2o_{side}']=arr
 fused=[np.zeros(3)]
 for i in range(1,len(pairs)):
  d=[relative(result[f'rf2o_{s}'][i-1],result[f'rf2o_{s}'][i]) for s in ['left','right']];inc=(d[0]+d[1])/2;inc[2]=math.atan2(sum(math.sin(v[2]) for v in d),sum(math.cos(v[2]) for v in d));fused.append(compose(fused[-1],inc))
 result['rf2o_dual_experimental']=np.array(fused);return result,elapsed

def main():
 p=argparse.ArgumentParser();p.add_argument('recording',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--rf2o',type=Path,required=True);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
 pairs,gt=load(a.recording)
 if len(pairs)<10:raise RuntimeError('Not enough synchronized scan pairs')
 ts=np.array([l['t'] for l,r in pairs]);truth=np.c_[[np.interp(ts,gt[:,0],gt[:,i]) for i in range(1,4)]].T;truth=np.array([relative(truth[0],v) for v in truth]);np.savez_compressed(a.output/'gt.npz',t=ts,pose=truth)
 print(f'{len(pairs)} synchronized pairs; {ts[-1]-ts[0]:.1f} sim seconds',flush=True)
 estimates,timings=rf2o(a.rf2o,pairs,a.output)
 wheel_csv=a.recording.parent/'camera'/'wheel_encoder_data.csv'
 if wheel_csv.exists():
  try:estimates['wheel_encoder']=wheel_path(wheel_csv,ts)
  except ValueError as exc:print(f'Wheel baseline skipped: {exc}',file=sys.stderr)
 args=SimpleNamespace(map_resolution=.06,mapping_every=1,map_observation_range=12.,mapping_range=10.,match_points=96,search_translation=.4,search_rotation_deg=12.,min_match_score=.12,max_map_cells=60000,hit_increment=3,miss_decay=2,display_threshold=5,evidence_cap=15,max_display_speed=3.,speed_smoothing=.25,lidar_offset_x=0.,lidar_offset_y=0.,map_point_stride=1,occluded_decay_every=0,pose_events=None)
 state=LiveState();rough=RoughLidarMapper(args,state);icps={'icp_scan_to_scan':ICP(1),'icp_local_10_scans':ICP(10)};paths={'rough':[]}|{name:[] for name in icps};timings.update({name:0. for name in paths});diagnostics=[]
 try:
  for i,(left,right) in enumerate(pairs):
   points=downsample(np.concatenate([cloud(left,'left'),cloud(right,'right')]))
   start=time.perf_counter();rough.process(points,ts[i],selected=True);timings['rough']+=time.perf_counter()-start;pose=state.snapshot(False)['pose'];paths['rough'].append([pose[0],pose[1],math.radians(pose[2])])
   for name,matcher in icps.items():
    start=time.perf_counter();pose,rmse,overlap,weak=matcher.step(points);timings[name]+=time.perf_counter()-start;paths[name].append(pose);diagnostics.append([ts[i],name,rmse,overlap,int(weak)])
   if i%50==0:print(f'processed {i}/{len(pairs)}',flush=True)
 finally:rough.close()
 estimates.update({name:np.array(v) for name,v in paths.items()});summary={}
 for name,poses in estimates.items():
  err=poses[:,:2]-truth[:,:2];distance=np.linalg.norm(err,axis=1);yaw=np.rad2deg(np.arctan2(np.sin(poses[:,2]-truth[:,2]),np.cos(poses[:,2]-truth[:,2])))
  with (a.output/f'{name}_comparison.csv').open('w') as f:
   writer=csv.writer(f);writer.writerow(['t','gt_x','gt_y','gt_yaw_rad','x','y','yaw_rad','position_error_m','yaw_error_deg']);writer.writerows(np.c_[ts,truth,poses,distance,yaw])
  summary[name]=dict(position_rmse_m=float(np.sqrt(np.mean(distance**2))),final_error_m=float(distance[-1]),max_error_m=float(distance.max()),final_yaw_error_deg=float(yaw[-1]),yaw_rmse_deg=float(np.sqrt(np.mean(yaw**2))),processing_ms_per_pair=1000*timings.get(name,0)/len(ts) if name in timings else None)
 with (a.output/'icp_diagnostics.csv').open('w') as f:
  w=csv.writer(f);w.writerow(['t','method','residual_rmse','overlap','weak_geometry']);w.writerows(diagnostics)
 metadata=dict(pairs=len(ts),duration_s=float(ts[-1]-ts[0]),gt_path_m=float(np.linalg.norm(np.diff(truth[:,:2],axis=0),axis=1).sum()),pair_max_dt_s=max(abs(l['t']-r['t']) for l,r in pairs),methods=summary,notes=['RF2O dual: experimental equal-weight fusion, not stock multi-lidar RF2O','ICP implementations are custom point-to-line, not CSM','No trajectory alignment beyond common initial pose; GT never enters estimators','Timing is offline processing, RF2O includes process startup','Identical paired scans; ICP/rough use downsampled fused cloud, RF2O retains polar per-sensor scans'])
 metadata['recording']=str(a.recording.resolve());metadata['recording_sha256']=hashlib.sha256(a.recording.read_bytes()).hexdigest();metadata['ground_truth']='Gazebo /odom, interpolation to scan-pair timestamps';metadata['sensor_extrinsics_m_rad']={'left':[1.63,.37,.785398],'right':[1.63,-.37,-.785398]};metadata['timing_note']='RF2O includes startup and text input/output; Python algorithms exclude input/output. Not directly comparable end-to-end runtimes.'
 (a.output/'summary.json').write_text(json.dumps(metadata,indent=2));print(json.dumps(metadata,indent=2),flush=True)
 import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
 fig,axs=plt.subplots(2,2,figsize=(15,10));axs[0,0].plot(truth[:,0],truth[:,1],'k',label='GT',lw=2)
 for name,poses in estimates.items():
  axs[0,0].plot(poses[:,0],poses[:,1],label=name);axs[0,1].plot(ts-ts[0],np.linalg.norm(poses[:,:2]-truth[:,:2],axis=1),label=name);axs[1,0].plot(ts-ts[0],np.rad2deg(np.unwrap(poses[:,2])),label=name);axs[1,1].plot(ts-ts[0],np.rad2deg(np.arctan2(np.sin(poses[:,2]-truth[:,2]),np.cos(poses[:,2]-truth[:,2]))),label=name)
 axs[1,0].plot(ts-ts[0],np.rad2deg(np.unwrap(truth[:,2])),'k',label='GT');axs[0,0].axis('equal')
 for ax,title in zip(axs.flat,['Trajectories (m)','Position error (m)','Heading (deg)','Heading error (deg)']):ax.set_title(title);ax.grid(alpha=.3);ax.legend(fontsize=7)
 fig.tight_layout();fig.savefig(a.output/'comparison.png',dpi=160)
if __name__=='__main__':main()
