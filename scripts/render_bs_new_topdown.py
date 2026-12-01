"""Orthographic SDF top view and registered overlays on the measured maps."""
from pathlib import Path
import json
import math

import numpy as np
from lxml import etree
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[1]
BASE=Path('/home/optimus/ros-projects/ros-data/results/real/20261112/183921_bs_rplidar_yaw270_odom')
REF=BASE/'new_map_web_1cm'
MAP=ROOT/'simulation/maps/bs_new'
ASSETS=ROOT/'simulation/models/bs_new_metric_assets'
SDF=etree.parse(str(MAP/'world.sdf'))
SCALE=.32
WEST_U,SOUTH_V=53.5,3512.0
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',26)
META=json.loads((BASE/'web_map_1px_1cm/map_metadata.json').read_text())
T=np.array(META['source_registration']['lidar_preview_to_user_image_matrix'])
Ti=np.linalg.inv(T)

def ref_px(x,y): return ((WEST_U+100*x)*SCALE,(SOUTH_V-100*y)*SCALE)

def lidar_px(x,y):
    uv=np.array([(WEST_U+100*x)/(11150/2048),(SOUTH_V-100*y)/(4002/735),1.])
    source=Ti@uv
    return tuple(source[:2]/(2048/2237))

def read_obj(path):
    vertices=[];faces=[]
    for s in path.read_text().splitlines():
        if s.startswith('v '): vertices.append([float(v) for v in s.split()[1:4]])
        elif s.startswith('f '): faces.append([int(v.split('/')[0])-1 for v in s.split()[1:]])
    return np.array(vertices),faces

def mesh_color(name):
    if 'oven' in name:return (165,120,54,125)
    if 'pen' in name:return (43,103,128,135)
    if 'robot' in name:return (176,111,26,170)
    if 'cardboard' in name:return (173,137,91,130)
    if 'paper' in name:return (218,205,170,140)
    if 'green' in name:return (38,121,95,160)
    if 'black' in name:return (63,72,79,165)
    if 'steel' in name:return (92,108,118,150)
    if 'blue' in name:return (65,101,138,155)
    return (120,115,104,145)

def render_layer(size,project):
    layer=Image.new('RGBA',size)
    entries=[]
    for model in SDF.xpath('//world/model'):
        name=model.get('name')
        if name.startswith('reference_marker_') or name.startswith('wall_column'):continue
        for vis in model.xpath('./link/visual'):
            uri=vis.findtext('./geometry/mesh/uri')
            if uri and uri.startswith('model://bs_new_metric_assets/'):
                path=ASSETS/uri.removeprefix('model://bs_new_metric_assets/')
                verts,faces=read_obj(path)
                color=mesh_color(name)
                for face in faces:
                    points=verts[face]
                    if len(points)<3:continue
                    # Ignore vertical walls for an uncluttered plan; their top
                    # edges are represented by narrow horizontal faces.
                    if abs(np.cross(points[1]-points[0],points[2]-points[0])[2])<1e-7:continue
                    entries.append((float(np.mean(points[:,2])),[(float(p[0]),float(p[1])) for p in points],color))
            elif name.startswith('reference_84_supports') or name=='legacy_robot_cell_low_pallet_stands':
                pose=vis.findtext('pose');size_box=vis.findtext('./geometry/box/size')
                if pose and size_box:
                    p=list(map(float,pose.split()));s=list(map(float,size_box.split()))
                    x,y,z=p[:3];w,h,d=s
                    entries.append((z+d/2,[(x-w/2,y-h/2),(x+w/2,y-h/2),(x+w/2,y+h/2),(x-w/2,y+h/2)],(69,82,89,85)))
    entries.sort(key=lambda q:q[0])
    draw=ImageDraw.Draw(layer,'RGBA')
    for _,poly,color in entries:
        draw.polygon([project(x,y) for x,y in poly],fill=color)
    # Orthographic perimeter and measured component footprints.
    for bounds,color,width in [((0,0,102.45,29.29),(190,35,38,255),5),
                               ((33.655,0,56.505,10.60),(223,135,0,255),4),
                               ((33.923,14.299,45.092,23.270),(0,150,205,255),4),
                               ((26.845,14.95,31.445,20.41),(188,0,170,255),4)]:
        x0,y0,x1,y1=bounds
        pts=[project(x0,y0),project(x1,y0),project(x1,y1),project(x0,y1)]
        draw.line(pts+[pts[0]],fill=color,width=width,joint='curve')
    for model in SDF.xpath('//world/model[starts-with(@name,"reference_marker_")]'):
        p=[float(v) for v in model.findtext('.//visual/pose').split()[:2]]
        x,y=project(*p)
        draw.ellipse((x-2.5,y-2.5,x+2.5,y+2.5),fill=(220,0,205,255))
    return layer

def measure(draw,project):
    for a,b,label in [((40,10.6),(40,14.299),'3.70 м'),
                      ((31.445,17),(33.923,17),'2.48 м')]:
        p,q=project(*a),project(*b)
        draw.line([p,q],fill=(0,20,230,255),width=5)
        for x,y in [p,q]:draw.ellipse((x-6,y-6,x+6,y+6),fill=(0,20,230,255))
        x,y=(p[0]+q[0])/2,(p[1]+q[1])/2
        draw.text((x+8,y-22),label,fill=(0,20,230,255),font=font,stroke_width=3,stroke_fill='white')

def main():
    reference=Image.open(REF/'old_web_all_84_markers.png').convert('RGBA')
    reference=reference.resize((round(reference.width*SCALE),round(reference.height*SCALE)),Image.Resampling.LANCZOS)
    layer=render_layer(reference.size,ref_px)
    top=Image.new('RGBA',reference.size,(246,246,243,255))
    top=Image.alpha_composite(top,layer)
    measure(ImageDraw.Draw(top),ref_px)
    top.convert('RGB').save(MAP/'bs_new_top_view_metric.png')
    overlay=Image.alpha_composite(reference,layer)
    measure(ImageDraw.Draw(overlay),ref_px)
    overlay.convert('RGB').save(MAP/'bs_new_on_old_web_84.png')

    lidar=Image.open(BASE/'map.png').rotate(90,expand=True).convert('RGBA')
    lidar_layer=render_layer(lidar.size,lidar_px)
    lidar=Image.alpha_composite(lidar,lidar_layer)
    measure(ImageDraw.Draw(lidar),lidar_px)
    lidar.convert('RGB').save(MAP/'bs_new_on_20261112_lidar.png')
    print('saved top view, 84-marker overlay, LiDAR overlay in',MAP)

if __name__=='__main__':main()
