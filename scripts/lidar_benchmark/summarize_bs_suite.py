#!/usr/bin/python3
"""Aggregate completed BS comparisons and render routes in world coordinates."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from compare import load,rot

LABELS={'rough':'Our matcher','icp_scan_to_scan':'ICP previous scan','icp_local_10_scans':'ICP last 10 scans','rf2o_left':'RF2O left','rf2o_right':'RF2O right','rf2o_dual_experimental':'RF2O dual (experimental)'}
COLORS={'rough':'#d62728','icp_scan_to_scan':'#9467bd','icp_local_10_scans':'#8c564b','rf2o_left':'#1f77b4','rf2o_right':'#ff7f0e','rf2o_dual_experimental':'#2ca02c'}
def main():
 p=argparse.ArgumentParser();p.add_argument('--suite',type=Path,required=True);p.add_argument('--obstacles',type=Path,required=True);a=p.parse_args();folders=sorted(f.parent.parent for f in a.suite.glob('*/report/summary.json'));polygons=json.loads(a.obstacles.read_text());rows=[];aggregate={};tracks=[];all_errors={}
 fig,axes=plt.subplots(2,3,figsize=(19,10));efig,eaxes=plt.subplots(2,3,figsize=(19,9))
 for folder,ax,eax in zip(folders,axes.flat,eaxes.flat):
  summary=json.loads((folder/'report/summary.json').read_text());meta=json.loads((folder/'route.json').read_text());pairs,gt=load(folder/'run.jsonl');ts=np.array([l['t'] for l,r in pairs]);origin=np.array([np.interp(ts[0],gt[:,0],gt[:,i]) for i in range(1,4)]);start=origin[:2];heading=origin[2];worldgt=gt[:,1:3];tracks.append((folder.name,worldgt))
  for poly in polygons:ax.add_patch(Polygon(poly,facecolor='#a6b4bd',alpha=.4,edgecolor='none'))
  ax.plot(worldgt[:,0],worldgt[:,1],color='black',label='GT',lw=2)
  extents=[worldgt]
  for name,m in summary['methods'].items():
   data=np.genfromtxt(folder/f'report/{name}_comparison.csv',delimiter=',',skip_header=1);world=data[:,4:6]@rot(heading).T+start;extents.append(world);ax.plot(world[:,0],world[:,1],color=COLORS[name],label=LABELS[name],alpha=.85,lw=1);eax.plot(data[:,0]-data[0,0],data[:,7],color=COLORS[name],label=LABELS[name],lw=1)
   errors=data[:,7];angle_errors=data[:,8];all_errors.setdefault(name,[]).append(errors)
   agg=aggregate.setdefault(name,dict(n=0,sq_error=0.,sq_yaw=0.,max_error_m=0.,over_025=0,over_05=0));agg['n']+=len(data);agg['sq_error']+=float(np.sum(errors**2));agg['sq_yaw']+=float(np.sum(angle_errors**2));agg['max_error_m']=max(agg['max_error_m'],float(errors.max()));agg['over_025']+=int(np.sum(errors>.25));agg['over_05']+=int(np.sum(errors>.5))
   rows.append(dict(route=folder.name,status=meta['status'],method=name,pairs=summary['pairs'],duration_s=summary['duration_s'],gt_path_m=summary['gt_path_m'],position_rmse_m=m['position_rmse_m'],max_error_m=m['max_error_m'],final_error_m=m['final_error_m'],yaw_rmse_deg=m['yaw_rmse_deg'],final_yaw_error_deg=m['final_yaw_error_deg'],fraction_error_over_025=float(np.mean(errors>.25))))
  pts=np.concatenate(extents);lo=pts.min(axis=0)-2;hi=pts.max(axis=0)+2;ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),xlabel='World X, m',ylabel='World Y, m',title=f'{folder.name}\n{meta["status"]}, {summary["gt_path_m"]:.1f} m, {summary["duration_s"]:.0f} s');ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=6)
  eax.set(title=folder.name,xlabel='Time, s',ylabel='Position error, m');eax.grid(alpha=.3);eax.legend(fontsize=6)
 for ax in list(axes.flat)[len(folders):]+list(eaxes.flat)[len(folders):]:ax.set_visible(False)
 fig.tight_layout();fig.savefig(a.suite/'routes_comparison.png',dpi=150);efig.tight_layout();efig.savefig(a.suite/'errors_comparison.png',dpi=150)
 with (a.suite/'summary.csv').open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 table={name:dict(position_rmse_m=math.sqrt(v['sq_error']/v['n']),yaw_rmse_deg=math.sqrt(v['sq_yaw']/v['n']),max_error_m=v['max_error_m'],fraction_over_025=v['over_025']/v['n'],fraction_over_05=v['over_05']/v['n'],p95_error_m=float(np.percentile(np.concatenate(all_errors[name]),95))) for name,v in aggregate.items()}
 (a.suite/'aggregate.json').write_text(json.dumps(table,indent=2))
 overview,oax=plt.subplots(figsize=(19,7))
 for poly in polygons:oax.add_patch(Polygon(poly,facecolor='#a6b4bd',alpha=.6,edgecolor='none'))
 for name,points in tracks:oax.plot(points[:,0],points[:,1],label=name,lw=2)
 oax.set(xlim=(0,95),ylim=(0,30),xlabel='World X, m',ylabel='World Y, m',title='BS: executed GT routes');oax.set_aspect('equal');oax.legend(fontsize=8);oax.grid(alpha=.25);overview.tight_layout();overview.savefig(a.suite/'routes_overview.png',dpi=150)
 print(json.dumps(table,indent=2));print('ROUTES',len(folders),'TOTAL_PATH_M',sum(json.loads((f/'report/summary.json').read_text())['gt_path_m'] for f in folders))
if __name__=='__main__':main()
