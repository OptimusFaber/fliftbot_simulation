"""Rectify bs_new XY geometry to the measured wall and marker metric frame.

Reads the preserved pre-rectification SDF, never the generated output.
"""
from pathlib import Path
import shutil

import numpy as np
from lxml import etree

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / 'simulation/maps/bs_new'
SOURCE = MAP / 'world_before_dimension_alignment.sdf'
DEST = MAP / 'world.sdf'
ASSETS = ROOT / 'simulation/models/bs_new_assets'
NEW_ASSETS = ROOT / 'simulation/models/bs_new_metric_assets'

# SDF marker positions = scale * measured metres + offset. These values were
# fitted to all 84 markers; the residual is < 0.01 mm.
SX, SY = 0.859518594, 0.823045272
OX, OY = 13.3295799, 3.41118865
# Wall centre lines read from old_web_all_84_markers.png (1 cm per pixel).
WEST_U, EAST_U = 53.5, 10298.5
NORTH_V, SOUTH_V = 583.0, 3512.0
HALL_X, HALL_Y = (EAST_U-WEST_U)/100, (SOUTH_V-NORTH_V)/100
X_LO, X_HI = 13.29399, 59.16483
Y_LO, Y_HI = 2.30865, 18.02971

def marker_x(x):
    return (x-OX)/SX + (786.0819712362553-WEST_U)/100

def marker_y(y):
    return (y-OY)/SY + (SOUTH_V-3009.5406086183057)/100

def piecewise(value, knots):
    for (a,fa),(b,fb) in zip(knots,knots[1:]):
        if value <= b:
            return fa+(value-a)*(fb-fa)/(b-a)
    a,fa=knots[-2];b,fb=knots[-1]
    return fb+(value-b)*(fb-fa)/(b-a)

XK = [(0,0),(X_LO,marker_x(X_LO)),(X_HI,marker_x(X_HI)),(93,HALL_X)]
YK = [(0,0),(Y_LO,marker_y(Y_LO)),(Y_HI,marker_y(Y_HI)),(30,HALL_Y)]

def fx(x): return piecewise(x,XK)
def fy(y): return piecewise(y,YK)

def oven_front(y):
    # The LiDAR drawing places the oven entrance 30 cm south of the v10 mesh.
    if y <= 7.8: return y
    if y < 8.0: return y - 0.25*(y-7.8)/0.2
    return y-0.25

def xy(x,y,kind=''):
    if kind == 'oven': y=oven_front(y)
    result = fx(x),fy(y)
    if kind == 'pen': result = result[0],result[1]+0.17
    return result

def pose_values(node):
    return [float(v) for v in node.text.split()]

def set_pose(node, v):
    node.text=' '.join(f'{a:.7f}' for a in v)

def dimension_transform(element, parent, kind):
    pose=element.find('pose')
    if pose is None: return
    p=pose_values(pose)
    x,y=parent[0]+p[0],parent[1]+p[1]
    box=element.find('./geometry/box/size')
    if box is not None:
        size=[float(v) for v in box.text.split()]
        xa,ya=xy(x-size[0]/2,y-size[1]/2,kind)
        xb,yb=xy(x+size[0]/2,y+size[1]/2,kind)
        p[:2]=[(xa+xb)/2,(ya+yb)/2]
        size[:2]=[xb-xa,yb-ya]
        box.text=' '.join(f'{a:.7f}' for a in size)
    else:
        p[:2]=xy(x,y,kind)
    set_pose(pose,p)

def transform_obj(path, parent, kind):
    out=[]
    for line in path.read_text().splitlines(keepends=True):
        if line.startswith('v '):
            v=[float(a) for a in line.split()[1:4]]
            x,y=xy(v[0]+parent[0],v[1]+parent[1],kind)
            line=f'v {x:.7f} {y:.7f} {v[2]+parent[2]:.7f}\n'
        out.append(line)
    path.write_text(''.join(out))

def main():
    if not SOURCE.exists():
        shutil.copy2(DEST,SOURCE)
    if NEW_ASSETS.exists(): shutil.rmtree(NEW_ASSETS)
    shutil.copytree(ASSETS,NEW_ASSETS)
    config=NEW_ASSETS/'model.config'
    config.write_text(config.read_text().replace('bs_measured_assets','bs_new_metric_assets'))

    tree=etree.parse(str(SOURCE))
    transformed_meshes=set()
    for model in tree.xpath('//world/model'):
        name=model.get('name') or ''
        model_pose=model.find('pose')
        parent=pose_values(model_pose)[:3] if model_pose is not None else [0,0,0]
        if model_pose is not None:
            set_pose(model_pose,[0,0,0,0,0,0])
        base_kind = ('oven' if name in ('confirmed_open_oven_walls','confirmed_oven_dark_frames')
                     else 'pen' if name.startswith('confirmed_pen_') or name=='pen_platforms_lightweight'
                     else '')
        for element in model.xpath('./link/visual | ./link/collision'):
            kind=base_kind
            if name=='reference_84_supports' and (element.get('name') or '').startswith('pen_'):
                kind='pen'
            mesh=element.find('./geometry/mesh/uri')
            if mesh is not None:
                uri=mesh.text
                if not uri.startswith('model://bs_new_assets/'):
                    continue
                rel=uri.removeprefix('model://bs_new_assets/')
                mesh.text='model://bs_new_metric_assets/'+rel
                if name.startswith('reference_marker_'):
                    dimension_transform(element,parent,'')
                else:
                    key=(rel,tuple(parent),kind)
                    if key not in transformed_meshes:
                        transform_obj(NEW_ASSETS/rel,parent,kind)
                        transformed_meshes.add(key)
            else:
                dimension_transform(element,parent,kind)

    for include in tree.xpath('//world/include'):
        pose=include.find('pose')
        if pose is not None:
            p=pose_values(pose)
            p[:2]=xy(p[0],p[1])
            set_pose(pose,p)

    # For unposed links with mesh geometry the parent pose is folded into OBJ.
    tree.write(str(DEST),encoding='utf-8',xml_declaration=True,pretty_print=True)
    print('wall',HALL_X,HALL_Y,'m; marker knots',XK,YK)
    print('models',len(tree.xpath('//world/model')),'meshes',len(transformed_meshes))

if __name__=='__main__': main()
