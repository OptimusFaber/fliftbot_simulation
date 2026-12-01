#!/usr/bin/env python3
"""Check generated warehouse geometry, resource resolution and walking route."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
from gen_bs import ROOT, REFERENCE, CONFIG


def rotation(r,p,y):
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])


def pose(e):
    p=list(map(float,e.findtext('pose','0 0 0 0 0 0').split()))
    return np.array(p[:3]),rotation(*p[3:])


def check():
    cfg=json.loads(CONFIG.read_text());w=E.parse(ROOT/'simulation/maps/bs_legacy/empty.sdf').getroot().find('world')
    L,W,H=(cfg['hall'][k] for k in ['length','width','height'])
    lidar=cfg.get('lidar_scan') or {}
    lidar_z=float(lidar.get('height_m',1.954))
    lidar_tol=float(lidar.get('slice_tolerance_m',0.08))
    obstacles=[];collisions=0;meshes=set()
    for parent in w.iter():
        for tag in ['model','link','visual','collision','sensor']:
            names=[e.get('name') for e in parent.findall(tag)]
            assert len(names)==len(set(names)),f'Duplicate {tag}'
    for uri in w.findall('.//mesh/uri'):
        value=uri.text;assert value.startswith('model://bs_assets/meshes/')
        local=ROOT/'simulation/models'/value.removeprefix('model://');assert local.is_file(),local
        meshes.add(str(local))
    for m in w.findall('model'):
        mt,mr=pose(m)
        for link in m.findall('link'):
            lt,lr=pose(link)
            for c in link.findall('collision'):
                collisions+=1;ct,cr=pose(c);rr=mr@lr@cr;center=mt+mr@lt+mr@lr@ct
                box=c.find('geometry/box/size');cyl=c.find('geometry/cylinder')
                if box is not None:
                    dims=np.array(list(map(float,box.text.split())));assert np.all(dims>0);ext=np.abs(rr)@(dims/2)
                elif cyl is not None:
                    r=float(cyl.findtext('radius'));length=float(cyl.findtext('length'));assert r>0 and length>0
                    axis=rr[:,2];ext=abs(axis)*length/2+r*np.sqrt(np.maximum(0,1-axis**2))
                else:raise AssertionError('Unexpected collision type')
                lo,hi=center-ext,center+ext
                assert np.all(np.isfinite(lo)) and np.all(np.isfinite(hi))
                if m.get('name')!='hall':
                    assert lo[0]>=-.2 and lo[1]>=-.2 and hi[0]<=L+.2 and hi[1]<=W+.2,(m.get('name'),lo,hi)
                    assert lo[2]>=-.05 and hi[2]<=H,(m.get('name'),lo,hi)
                if hi[2]>lidar_tol and lo[2]<lidar_z+lidar_tol:
                    obstacles.append((m.get('name'),lo[:2],hi[:2]))
    lower=np.array([lo for _,lo,_ in obstacles]);upper=np.array([hi for _,_,hi in obstacles])
    def clear(point,radius):
        delta=np.maximum(np.maximum(lower-np.array(point),np.array(point)-upper),0)
        return [obstacles[i][0] for i in np.flatnonzero(np.sum(delta*delta,axis=1)<radius*radius)]
    assert not clear(cfg['spawn'][:2],1.4),'Spawn not clear for robot plus forks'
    route0=cfg['route'][0]['xy']
    assert route0==cfg['spawn'][:2], 'Route start must match spawn beside SW toilet cutout'
    assert not clear(route0,.25),'Route start blocked'
    assert len(w.findall("model[@name='restroom_block']"))==1
    assert len([m for m in w.findall('model') if m.get('name').startswith('heating_chamber_')])==12
    assert len([m for m in w.findall('model') if m.get('name').startswith('pallet_buffer_')])==6
    assert len([m for m in w.findall('model') if m.get('name').startswith('robot_pallet_place_')])==2
    robot_east=cfg['robot_cell'][0]+cfg['robot_cell'][2]/2
    assert abs(cfg['static_plan']['buffer_bounds'][0]-robot_east-float(cfg['static_plan']['buffer_gap_m']))<1e-6
    assert abs(cfg['static_plan']['buffer_bounds'][2]-cfg['static_plan']['buffer_bounds'][0]-6*cfg['chambers']['pitch'])<1e-6
    assert cfg['warming_staging'].get('pen_count',6)==6
    assert abs(cfg['static_plan']['buffer_bounds'][1]-cfg['chambers']['depth']-cfg['measured']['oven_pen_corridor_m'])<1e-6
    assert abs(cfg['chambers']['pitch']-1.63)<1e-6
    assert abs(cfg['chambers']['depth']-8.0)<1e-6
    assert abs(cfg['chambers']['height']-2.75)<1e-6
    assert cfg['north_entrances']['left']==[6.0,12.0]
    assert cfg['north_entrances']['right'] is None
    assert cfg['east_entrance']['y']==[22.0,28.0]
    assert cfg['static_plan']['toilet_stairs']['bounds']==[0.0,4.5,1.0,8.5]
    assert cfg['static_plan']['toilet_stairs']['ascend']=='-y'
    gap_x=(cfg['robot_cell'][0]+cfg['robot_cell'][2]/2+cfg['static_plan']['buffer_bounds'][0])/2
    for y in np.linspace(cfg['static_plan']['buffer_bounds'][1]+.2,24.0,40):
        assert not clear([gap_x,y],.45),(y,clear([gap_x,y],.45))
    aisle_y=cfg['chambers']['depth']+cfg['measured']['oven_pen_corridor_m']/2
    for x in np.linspace(cfg['chambers']['start_x']+.4,cfg['chambers']['start_x']+cfg['chambers']['count']*cfg['chambers']['pitch']-.4,80):
        assert not clear([x,aisle_y],.4),(x,clear([x,aisle_y],.4))
    assert abs(float(cfg.get('warming_staging',{}).get('pen_height_m',0))
               -float(cfg['chambers']['height']))<1e-6
    # The north aisle must connect the north entrance to the relocated east door.
    corridor_y=sum(cfg['north_entrances']['clear_corridor_y'])/2
    # Start inside the 6 m doorway, clear of the booth ending at X=6.
    for x in np.linspace(cfg['north_entrances']['left'][0]+.8,L-1.2,400):
        assert not clear([x,corridor_y],.65),(x,clear([x,corridor_y],.65))
    route=cfg['route'];violations=[]
    for a,b in zip(route,route[1:]):
        waypoints=[a['xy'],*a.get('via_to_next',[]),b['xy']]
        for pa,pb in zip(waypoints,waypoints[1:]):
            pa,pb=np.array(pa),np.array(pb)
            for t in np.linspace(0,1,int(np.linalg.norm(pb-pa)/.1)+2):
                p=pa+(pb-pa)*t;hits=clear(p,.25)
                if hits:violations.append((a['t'],b['t'],p.tolist(),sorted(set(hits))))
    assert not violations,violations[:5]
    assert not any(m.get('name','').startswith('sketch_column_') for m in w.findall('model'))
    report={'hall_m':[L,W,H],'collision_primitives':collisions,'shared_meshes':len(meshes),'spawn_clear_radius_m':1.4,'route_start_xy':list(cfg['spawn'][:2]),'dryer_count':12,'pallet_pen_count':6,'robot_pallet_places':2,'interior_columns':0,'north_corridor_clear_radius_m':.65,'robot_buffer_gap_clear_m':.45,'walking_route_clear_radius_m':.25,'lidar_slice_m':lidar_z,'lidar_slice_tolerance_m':lidar_tol,'note':f'AABB obstacle clearance at the DePHAN horizontal slice z={lidar_z:.3f}±{lidar_tol:.2f} m; not a motion-planning proof.','passed':True}
    (REFERENCE/'geometry_checks.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))


if __name__=='__main__':check()
