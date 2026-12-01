#!/usr/bin/env python3
"""Render real Gazebo camera images and a plan of the generated warehouse.

Usage: python3 .../preview_bs.py [--render]
Plan requires matplotlib. Rendering uses local Ignition transport and Pillow;
it runs an isolated server and does not stop the user's simulator.
"""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import xml.etree.ElementTree as E
from gen_bs import ROOT, REFERENCE, CONFIG, node, model, nums


def plan():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Polygon, Patch
    cfg=json.loads(CONFIG.read_text());inv=json.loads((REFERENCE/'inventory.json').read_text())
    fig,ax=plt.subplots(figsize=(17,9))
    L,W=cfg['hall']['length'],cfg['hall']['width']
    ax.add_patch(Rectangle((0,0),L,W,facecolor='#e9e7e0',edgecolor='#303535',lw=2))
    colors={'racks':'#507660','rear_stock':'#a39471','wrapped_stock':'#c4c8c6','warming_pallets':'#cc994d','paper_rolls':'#bba172','robot_cell':'#e3b334','robot_pallet_places':'#f0d67b','chambers':'#bac1c5','machines':'#397d64','work_tables':'#65736b','unwinders':'#708455','trolleys':'#565b53','roller_conveyors':'#768078','scrap_bags':'#ceccbf','empty_pallets':'#998052','cubbies':'#c4a674','cabinet':'#a4abad','restroom':'#9aafb9','stairs':'#6f7474','fixed_machine':'#416c65','buffers':'#e3c56a','columns':'#323e47','wall_boxes':'#c4a060','pallet_jacks':'#e3b334','storage_cabinets':'#356b8c','wall_fans':'#4d5355','work_annex':'#8fa0a8','ceiling_markers':'#111111'}
    work_areas=[cfg['static_plan']['work_area']['bounds'],*(cfg['static_plan'].get('extra_work_areas') or [])]
    for work in work_areas:
        ax.add_patch(Rectangle(work[:2],work[2]-work[0],work[3]-work[1],facecolor='#d5ddd4',edgecolor='#698373',ls='--'))
    for item in inv['models']:
        if not item['footprint']:continue
        x,y,z,roll,pitch,yaw=item['pose'];dx,dy=item['footprint'];co,si=math.cos(yaw),math.sin(yaw)
        pts=[(x+co*a-si*b,y+si*a+co*b) for a,b in [(-dx/2,-dy/2),(dx/2,-dy/2),(dx/2,dy/2),(-dx/2,dy/2)]]
        if item['kind']=='fixed_machine':pts=cfg['static_plan']['fixed_machine']['outline']
        # Stairs geometry is authored in world AABB; draw that AABB, not a wrong origin-centered box.
        if item['kind']=='stairs':
            sb=(cfg.get('static_plan') or {}).get('toilet_stairs',{}).get('bounds')
            if sb:
                pts=[(sb[0],sb[1]),(sb[2],sb[1]),(sb[2],sb[3]),(sb[0],sb[3])]
        ax.add_patch(Polygon(pts,facecolor=colors[item['kind']],edgecolor='#444',lw=.5,alpha=.55 if item['kind']=='buffers' else 1))
    # Door openings on the hall outline (gaps in the wall stroke).
    north_doors=[]
    for key in ('left','right'):
        v=cfg['north_entrances'].get(key)
        if v and len(v)==2:north_doors.append((float(v[0]),float(v[1])))
    east=cfg.get('east_entrance') or {}
    ey=east.get('y')
    # Wall segments with door gaps drawn as thick dark lines; openings as white notches + labels.
    def wall_segs(total0,total1,gaps):
        gaps=sorted((max(total0,a),min(total1,b)) for a,b in gaps if b>a)
        segs=[];cur=total0
        for a,b in gaps:
            if a>cur:segs.append((cur,a))
            cur=max(cur,b)
        if cur<total1:segs.append((cur,total1))
        return segs,gaps
    n_segs,n_gaps=wall_segs(0,L,north_doors)
    for a,b in n_segs:
        ax.plot([a,b],[W,W],color='#222',lw=3,solid_capstyle='butt',zorder=5)
    for a,b in n_gaps:
        ax.plot([a,b],[W,W],color='#e9e7e0',lw=4,solid_capstyle='butt',zorder=6)
        ax.add_patch(Rectangle((a,W-.35),b-a,.35,facecolor='#d9e6f2',edgecolor='#2864ad',lw=1.2,zorder=7))
        ax.text((a+b)/2,W+.55,f'Дверь X=[{a:g},{b:g}]',ha='center',va='bottom',fontsize=8,color='#2864ad')
    if ey and len(ey)==2:
        e_segs,e_gaps=wall_segs(0,W,[(float(ey[0]),float(ey[1]))])
        for a,b in e_segs:
            ax.plot([L,L],[a,b],color='#222',lw=3,solid_capstyle='butt',zorder=5)
        for a,b in e_gaps:
            ax.plot([L,L],[a,b],color='#e9e7e0',lw=4,solid_capstyle='butt',zorder=6)
            ax.add_patch(Rectangle((L-.35,a),.35,b-a,facecolor='#d9e6f2',edgecolor='#2864ad',lw=1.2,zorder=7))
            ax.text(L+.55,(a+b)/2,f'Дверь Y=[{a:g},{b:g}]',ha='left',va='center',fontsize=8,color='#2864ad',rotation=90)
    else:
        ax.plot([L,L],[0,W],color='#222',lw=3,zorder=5)
    ax.plot([0,L],[0,0],color='#222',lw=3,zorder=5)
    ax.plot([0,0],[0,W],color='#222',lw=3,zorder=5)
    for txt,x,y in [('Туалет',6,2.2),('Рабочая область',27,4.5),('12 печей',46,4),('6 загонов',40.9,14.3),('Станок тубусов',15.6,19),('Робот',30.9,14.4),('Стеллажи',42,23),('Ряды палет',51,15),('Высокие палеты',51,19.5),('Горы палет',78,20),('Горы палет',89,4.5),('Рабочая зона',67,3),('Катушки у стены',50,29.2),('Сквозной проход',53,27.2),('Лестница',0.8,6.5),('Будка',3,28.5)]:
        ax.text(x,y,txt,ha='center',va='center',fontsize=9,bbox=dict(facecolor='white',edgecolor='none',alpha=.8))
    ax.annotate('',xy=(40.9,11.3),xytext=(40.9,8.0),arrowprops=dict(arrowstyle='<->',color='#394c62'))
    ax.text(42.4,9.6,'3,3 м',ha='left',fontsize=8,color='#394c62')
    ax.annotate('',xy=(36.0,14),xytext=(33.3,14),arrowprops=dict(arrowstyle='<->',color='#394c62'))
    ax.text(34.65,13.4,'2,7 м',ha='center',fontsize=8,color='#394c62')
    points=[p['xy'] for p in cfg['route']];walk=[xy for p in cfg['route'] for xy in [p['xy'],*p.get('via_to_next',[])]];xs,ys=zip(*walk)
    ax.plot(xs,ys,'--',lw=1.8,color='#bf4334',alpha=.8)
    for i in range(len(cfg['route'])):
        p=cfg['route'][i];x,y=p['xy'];ax.plot(x,y,'o',color='#bf4334',ms=4);ax.annotate(f"{p['t']} с",(x,y),xytext=(3,-13) if p['t'] in [295,400] else (3,5),textcoords='offset points',fontsize=8,color='#a83020')
    for a,b in [(4,5),(6,7),(8,9)]:
        x,y=points[a];xx,yy=points[b];ax.annotate('',xy=((x+xx)/2,(y+yy)/2),xytext=(x,y),arrowprops=dict(arrowstyle='->',color='#bf4334'))
    sx,sy=cfg['spawn'][:2];ax.plot(sx,sy,marker='^',color='#2864ad',ms=9);ax.text(sx,sy-1.5,f'Fliftbot ({sx:g}, {sy:g})',ha='center',fontsize=9,color='#2864ad')
    ax.text(9,5.3,'Старт маршрута (9, 6)',ha='center',fontsize=9,color='#a83020')
    ax.set(xlim=(-1,L+2.5),ylim=(-1,W+2),xlabel='Длина X, м',ylabel='Ширина Y, м',title=f'Склад {L} × {W} м — статичный план коллеги + объекты из видео')
    ax.set_aspect('equal');ax.set_xticks(range(0,int(L)+1,3));ax.set_yticks(range(0,int(W)+1,3));ax.grid(alpha=.14)
    fig.text(.5,.06,'Сетка: 3 м. Старт уточнён пользователем; остальной пунктир — предполагаемый маршрут.\n*Типы двух объектов интерпретированы; границы сняты со схемы. Область со знаком «?» заполнена по видео.',ha='center',fontsize=10,color='#555')
    ax.legend(handles=[Patch(facecolor=colors[k],label=v) for k,v in [('rear_stock','Штабели'),('racks','Стеллажи'),('paper_rolls','Бумажные рулоны'),('robot_cell','Робот'),('buffers','Буферы палет'),('stairs','Лестница'),('wall_boxes','Коробки')]]+[Patch(facecolor='#d9e6f2',edgecolor='#2864ad',label='Двери')],loc='upper left',bbox_to_anchor=(0,-.12),ncol=7,frameon=False)
    fig.subplots_adjust(bottom=.22,top=.93,left=.055,right=.99);fig.savefig(REFERENCE/'layout.png',dpi=150);plt.close(fig)


def render():
    from PIL import Image
    views={
        'overview':([-8,-38,62],[55,15,0]),
        'entrance':([6,9,1.75],[35,12,1.75]),
        'toilet_stairs':([3.2,10.5,2.4],[0.5,5.2,3.4]),
        'chamber_aisle':([35,12.4,1.75],[68,12.4,1.75]),
        'rear_storage':([65,12.2,2.3],[84,20,2.8]),
        'return_aisle':([99,27.5,1.75],[35,27.5,1.75]),
        'core_detail':([65,18.4,2.0],[67,18.4,2.1]),
        # Directly below arm.1 (code 16367) to review its ceiling texture.
        'marker_closeup':([30,13.5,8.0],[30,13.5,8.45]),
        # Side view at the spawn point: shows the three horizontal camera housings.
        'robot_cameras':([4.0,6.4,1.65],[6.0,9.0,1.05]),
        # Head-side view exposes the paired forward camera housings.
        'robot_forward_cameras':([8.5,10.2,1.65],[6.9,9.0,1.08]),
        # Top-down view shows all four camera mounting positions at once.
        'robot_camera_layout':([6.0,9.0,2.3],[6.0,9.0,0.5]),
        # Side-and-top angle for the DePHAN mounting tubes below 3C.
        'robot_dephan_mount':([8.6,7.2,2.45],[6.9,9.1,1.42]),
    }
    with tempfile.TemporaryDirectory(prefix='warehouse-render-') as tmp:
        tmp=Path(tmp);tree=E.parse(ROOT/'simulation/maps/bs_legacy/world.sdf');w=tree.getroot().find('world')
        for name,(a,b) in views.items():
            dx,dy,dz=[b[i]-a[i] for i in range(3)];yaw=math.atan2(dy,dx);pitch=-math.atan2(dz,math.hypot(dx,dy))
            link=model(w,'review_camera_'+name,(*a,0,pitch,yaw))
            sensor=node(link,'sensor',name='camera',type='camera');node(sensor,'always_on','true');node(sensor,'update_rate','0.5');node(sensor,'topic','/warehouse_review/'+name)
            camera=node(sensor,'camera');node(camera,'visibility_mask','268435453' if name=='overview' else '268435455');node(camera,'horizontal_fov','1.25');im=node(camera,'image');node(im,'width','1440');node(im,'height','900');node(im,'format','R8G8B8')
            clip=node(camera,'clip');node(clip,'near','.08');node(clip,'far','160')
        # An upward GPU ray verifies that the real simulation roof is sensed.
        probe=model(w,'roof_probe',(5,15,1.2,0,-math.pi/2,0))
        sensor=node(probe,'sensor',name='roof_ray',type='gpu_lidar');node(sensor,'always_on','true');node(sensor,'update_rate','1');node(sensor,'topic','/warehouse_review/roof')
        lidar=node(sensor,'lidar');scan=node(lidar,'scan');horizontal=node(scan,'horizontal')
        for key,value in [('samples','3'),('resolution','1'),('min_angle','-.001'),('max_angle','.001')]:node(horizontal,key,value)
        rr=node(lidar,'range')
        for key,value in [('min','.1'),('max','20'),('resolution','.01')]:node(rr,key,value)
        world=tmp/'review.sdf';tree.write(world,encoding='utf-8',xml_declaration=True)
        resource_path = ':'.join(map(str, (
            ROOT / 'simulation/models/.runtime',
            ROOT / 'simulation/models',
        )))
        env=os.environ.copy();env.update(IGN_PARTITION=f'warehouse_review_{os.getpid()}',IGN_IP='127.0.0.1',IGN_GAZEBO_RESOURCE_PATH=resource_path)
        log_path=tmp/'gazebo.log'
        with log_path.open('w') as log:
            server=subprocess.Popen(['ign','gazebo','-s','-r','-v','2',str(world)],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            pool=ThreadPoolExecutor(max_workers=len(views)+1)
            pending={name:pool.submit(subprocess.run,['ign','topic','-e','--json-output','-n','1','-t','/warehouse_review/'+name],env=env,capture_output=True,text=True,timeout=110) for name in [*views,'roof']}
            try:
                for name,future in pending.items():
                    result=future.result()
                    if result.returncode:raise RuntimeError(result.stderr)
                    raw=result.stdout;msg=json.loads(raw[raw.index('{'):])
                    if name=='roof':
                        expected=json.loads(CONFIG.read_text())['hall']['height']-1.2
                        assert all(abs(float(r)-expected)<.08 for r in msg['ranges']), msg['ranges']
                        (REFERENCE/'roof_probe.json').write_text(json.dumps({'expected_m':expected,'ranges_m':msg['ranges'],'passed':True},indent=2)+'\n')
                        print('GPU roof probe passed',flush=True)
                        continue
                    data=base64.b64decode(msg['data'])
                    width,height=int(msg['width']),int(msg['height']);step=int(msg['step'])
                    im=Image.frombytes('RGB',(width,height),data,'raw','RGB',step)
                    im.save(REFERENCE/(name+'.png'));print('Rendered',name,flush=True)
            finally:
                pool.shutdown(wait=True,cancel_futures=True)
                os.killpg(server.pid,signal.SIGINT)
                try:server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGKILL);server.wait()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--render',action='store_true');args=parser.parse_args()
    plan()
    if args.render:render()
