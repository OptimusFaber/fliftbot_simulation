#!/usr/bin/env python3
"""Build the warehouse, simulation-ready meshes, object inventory and plan.

Geometry is a topological interpretation of videos, not measured camera SLAM.
Only the hall width and minimum length come from the user's measurements.
"""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as E
import cv2
import yaml
from bs_meshes import generate as generate_meshes, triangle_mesh

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / 'simulation/config/bs.json'
REFERENCE = ROOT / 'simulation/reference/bs'
NAV_LABELS = ROOT / 'scripts/simulator/tools/navigation_labels'
if str(NAV_LABELS) not in sys.path:
    sys.path.insert(0, str(NAV_LABELS))
from creator import Marker
GREEN = '0.08 0.30 0.21 1'
WOOD = '0.64 0.47 0.28 1'
KRAFT = '0.70 0.58 0.39 1'
STEEL = '0.36 0.39 0.39 1'
DARK = '0.16 0.14 0.12 1'
YELLOW = '0.95 0.66 0.04 1'
WHITE = '0.78 0.78 0.73 1'
INVENTORY = []


def node(parent, tag, text=None, **attrs):
    e = E.SubElement(parent, tag, attrs)
    if text is not None:
        e.text = str(text)
    return e


def nums(values):
    return ' '.join(f'{v:.5f}' for v in values)


def model(world, name, pose, kind=None, footprint=None):
    m = node(world, 'model', name=name)
    node(m, 'static', 'true')
    node(m, 'pose', nums(pose))
    if kind:
        INVENTORY.append(dict(name=name,kind=kind,pose=list(pose),footprint=footprint))
    return node(m, 'link', name='body')


def shape(link, name, xyz, size, color=WOOD, rotation=(0,0,0), cylinder=False,
          collision=True, visual=True, mesh=None, transparency=0):
    kinds = (['collision'] if collision else []) + (['visual'] if visual else [])
    for kind in kinds:
        item = node(link, kind, name=name+'_'+kind)
        node(item, 'pose', nums((*xyz,*rotation)))
        g = node(item, 'geometry')
        if mesh and kind == 'visual':
            mm = node(g, 'mesh')
            node(mm, 'uri', f'model://bs_assets/meshes/{mesh}.dae')
            node(mm, 'scale', nums(size))
        elif cylinder:
            c = node(g, 'cylinder'); node(c, 'radius', size[0]); node(c, 'length', size[1])
        else:
            node(node(g, 'box'), 'size', nums(size))
        if kind == 'visual':
            mat = node(item, 'material'); node(mat, 'ambient', color); node(mat, 'diffuse', color)
            if transparency: node(item,'transparency',transparency)


def ceiling_marker(w, marker, texture_dir, marker_z):
    """Add one downward-facing, texture-mapped navigation marker."""
    code = int(marker['code'])
    diameter = float(marker['flag'])
    x, y = float(marker['x']) / 100.0, float(marker['y']) / 100.0
    texture_name = f'{code}.png'
    texture_path = texture_dir / texture_name
    if not texture_path.exists():
        # assignment.yaml stores the already encoded 16-bit ring code.
        image = Marker(
            code=code,
            radius=512,
            bits=16,
            center_type='circle',
            encode_1_to='white',
            use_hamming=False,
        ).image
        cv2.imwrite(str(texture_path), image)
    link = model(
        w, f'ceiling_marker_{marker["index"]:03}_{code}',
        (x, y, 0, 0, 0, 0), 'ceiling_markers', (diameter, diameter),
    )
    visual = node(link, 'visual', name='marker_visual')
    node(visual, 'pose', nums((0, 0, marker_z, 0, 0, 0)))
    geometry = node(visual, 'geometry')
    plane = node(geometry, 'plane')
    # The camera and robot are below the marker, so expose its lower face.
    node(plane, 'normal', '0 0 -1')
    node(plane, 'size', nums((diameter, diameter)))
    material = node(visual, 'material')
    node(material, 'diffuse', '1 1 1 1')
    pbr = node(material, 'pbr')
    metal = node(pbr, 'metal')
    node(metal, 'albedo_map',
         f'model://bs_assets/textures/markers/{texture_name}')


def ceiling_markers(w, cfg, asset):
    """Import BS marker positions and codes, preserving the source assignment."""
    spec = cfg.get('ceiling_markers') or {}
    if not spec.get('enabled', False):
        return
    assignment_path = (ROOT / spec['assignment']).resolve()
    data = yaml.safe_load(assignment_path.read_text())
    assignments = [
        marker for marker in (data.get('assignment') or [])
        if not str(marker.get('marker_label', '')).startswith('extra')
    ]
    if not assignments:
        raise ValueError(f'No markers in {assignment_path}')
    texture_dir = asset / 'textures/markers'
    texture_dir.mkdir(parents=True, exist_ok=True)
    # This directory is owned by the BS generator. Rebuild textures to apply
    # generator settings and remove unused `extra_*` marker assets.
    for texture in texture_dir.glob('*.png'):
        texture.unlink()
    default_z = float(spec.get('z', cfg['hall']['height'] - .015))
    label_heights = spec.get('label_heights_m') or {}
    for marker in assignments:
        marker_label = str(marker.get('marker_label', ''))
        marker_z = default_z
        for prefix, height in label_heights.items():
            if marker_label.startswith(str(prefix)):
                marker_z = float(height)
                break
        ceiling_marker(w, marker, texture_dir, float(marker.get('height_m', marker_z)))


def beam(link, name, a, b, width, color, collision=True):
    delta = [b[i]-a[i] for i in range(3)]
    length = math.sqrt(sum(v*v for v in delta))
    pitch = math.acos(delta[2]/length)
    yaw = math.atan2(delta[1],delta[0])
    shape(link,name,[(a[i]+b[i])/2 for i in range(3)],(width,width,length),color,
          rotation=(0,pitch,yaw),collision=collision)


PALLET = {'width': 1.25, 'height': 1.40, 'depth': 1.05}


def apply_measured(cfg):
    measured=cfg.get('measured') or {}
    pallet=measured.get('pallet') or {}
    PALLET['width']=float(pallet.get('width',1.25))
    PALLET['height']=float(pallet.get('height',1.40))
    PALLET['depth']=float(pallet.get('depth',1.05))


def pallet(link, z=0, width=None, length=None, prefix='pallet', at=(0,0)):
    # Open fork pockets; static support geometry, not a liftable rigid-body asset.
    width=PALLET['width'] if width is None else width
    length=PALLET['depth'] if length is None else length
    ox,oy=at
    for i,y in enumerate([-width*.39,0,width*.39]):
        for j,x in enumerate([-length*.38,0,length*.38]):
            shape(link,f'{prefix}_block_{i}_{j}',(x+ox,y+oy,z+.06),(.14,.12,.10),WOOD)
        shape(link,f'{prefix}_bottom_{i}',(ox,y+oy,z+.015),(length,.12,.03),WOOD)
    for i in range(5):
        shape(link,f'{prefix}_board_{i}',(-length/2+.08+i*(length-.16)/4+ox,oy,z+.13),(.16,width,.035),WOOD)


def wheeled_pallet(link, z=0, prefix='pallet', at=(0,0)):
    ox,oy=at
    pallet(link, z=z, prefix=prefix, at=at)
    load_h=PALLET['height']-.18
    shape(link,f'{prefix}_load',(ox,oy,z+.18+load_h/2),(PALLET['depth']-.04,PALLET['width']-.04,load_h),KRAFT)
    for i,x in enumerate([-.42,.42]):
        for j,y in enumerate([-.46,.46]):
            shape(link,f'{prefix}_wheel_{i}_{j}',(x+ox,y+oy,z+.07),(.08,.05),DARK,
                  rotation=(math.pi/2,0,0),cylinder=True)


def steel_pen(link, length=2.45, width=1.45, height=1.05, open_side='-y',
              prefix='pen', plywood=False, solid_collision=True):
    """U-shaped steel cage that a wheeled pallet drives into."""
    hx,hy=length/2,width/2
    posts=[(-hx,-hy),(hx,-hy),(hx,hy),(-hx,hy)]
    if width>3:
        for t in (1/3,2/3):
            yy=-hy+t*width
            posts.extend([(-hx,yy),(hx,yy)])
    if length>3:
        for t in (1/3,2/3):
            xx=-hx+t*length
            posts.extend([(xx,-hy),(xx,hy)])
    for i,(x,y) in enumerate(posts):
        shape(link,f'{prefix}_post_{i}',(x,y,height/2),(.08,.08,height),STEEL)
    sides={
        '+x':((hx,0),(0.08,width)),
        '-x':((-hx,0),(0.08,width)),
        '+y':((0,hy),(length,0.08)),
        '-y':((0,-hy),(length,0.08)),
    }
    n_rails=max(3,int(height/.85))
    for name,(center,size) in sides.items():
        if name==open_side:
            continue
        sx,sy=size
        if solid_collision:
            shape(link,f'{prefix}_wall_{name}',(*center,height/2),
                  (sx,sy,height),STEEL,visual=False)
        for k in range(n_rails):
            z=.35+k*(height-.55)/max(n_rails-1,1)
            shape(link,f'{prefix}_rail_{name}_{k}',(*center,z),(*size,.07),
                  STEEL,collision=not solid_collision)
        shape(link,f'{prefix}_top_{name}',(*center,height-.05),(*size,.08),
              STEEL,collision=not solid_collision)
    if plywood:
        # Solid bay dividers as in the warehouse photo (open south face).
        for side,sx in (('-x',-hx),( '+x',hx)):
            if open_side==side:continue
            shape(link,f'{prefix}_ply_{side}',(sx,0,height/2-.05),(.04,width-.12,height-.15),WOOD)


def carton_stack(w,name,x,y,yaw=0,tiers=3):
    link=model(w,name,(x,y,0,0,0,yaw),'wall_boxes',(1.15,.75))
    for t in range(tiers):
        jitter=(t%2)*.04
        shape(link,f'carton_{t}',(jitter,0,.2+t*.41),(1.12-t*.03,.72,.40),KRAFT)


def pallet_jack(w,name,x,y,yaw=0):
    link=model(w,name,(x,y,0,0,0,yaw),'pallet_jacks',(1.65,.75))
    for side in (-1,1):
        shape(link,f'fork_{side}',(.25,side*.27,.10),(1.45,.10,.10),YELLOW)
        shape(link,f'load_wheel_{side}',(.88,side*.27,.08),(.07,.05),DARK,
              rotation=(math.pi/2,0,0),cylinder=True)
    shape(link,'body',(-.55,0,.28),(.38,.65,.42),YELLOW)
    for side in (-1,1):
        shape(link,f'steer_wheel_{side}',(-.62,side*.25,.10),(.10,.06),DARK,
              rotation=(math.pi/2,0,0),cylinder=True)
    beam(link,'handle',(-.72,0,.42),(-1.02,0,1.25),.05,DARK)
    shape(link,'grip',(-1.02,0,1.27),(.08,.38,.08),DARK)


def storage_cabinet(w,name,x,y,yaw=0):
    link=model(w,name,(x,y,0,0,0,yaw),'storage_cabinets',(.55,1.15))
    shape(link,'body',(0,0,1.05),(.55,1.15,2.1),'.12 .34 .50 1')
    for z in (.48,.98,1.48):
        shape(link,f'shelf_{z}',(-.30,0,z),(.03,1.05,.04),STEEL,collision=False)
    shape(link,'handle',(-.31,.23,1.05),(.025,.05,.22),WHITE,collision=False)


def work_table(w,name,x,y,yaw=0):
    link=model(w,name,(x,y,0,0,0,yaw),'work_tables',(1.8,.9))
    shape(link,'top',(0,0,.85),(1.8,.9,.08),STEEL)
    for xx in (-.78,.78):
        for yy in (-.33,.33):
            shape(link,f'leg_{xx}_{yy}',(xx,yy,.42),(.06,.06,.84),GREEN)
    shape(link,'box',(0.35,0,.18),(.55,.55,.35),KRAFT)


def stairs(w,name,bounds,height,ascend='+y'):
    """Build stairs inside AABB bounds. ascend is one of +x,-x,+y,-y (direction toward the top)."""
    x0,y0,x1,y1=bounds
    count=8
    link=model(w,name,(0,0,0,0,0,0),'stairs',(x1-x0,y1-y0))
    axis=ascend[-1]
    sign=1 if ascend.startswith('+') else -1
    hand_z0,hand_z1=.95,height+.95
    if axis=='y':
        run=y1-y0
        depth=run/count
        for i in range(count):
            h=height*(i+1)/count
            if sign>0:
                cy=y0+(i+.5)*depth
            else:
                cy=y1-(i+.5)*depth
            # thin tread + riser so the volume under the flight stays open
            shape(link,f'tread_{i}',((x0+x1)/2,cy,h-.04),(x1-x0,depth+.02,.08),STEEL)
            shape(link,f'riser_{i}',((x0+x1)/2,cy+(sign*(-depth/2+.03)),h/2-.04),(x1-x0,.06,h-.08),STEEL)
        # outer handrail only (inner side is flush to the wall)
        rail_x=x1-.07 if abs(x0)<.2 else x0+.07
        y_bottom,y_top=(y0,y1) if sign>0 else (y1,y0)
        beam(link,'handrail',(rail_x,y_bottom,hand_z0),(rail_x,y_top,hand_z1),.05,YELLOW)
        beam(link,'midrail',(rail_x,y_bottom,hand_z0*.55),(rail_x,y_top,hand_z1*.55+hand_z0*.2),.04,YELLOW)
        for i in range(count+1):
            t=i/count
            yy=y_bottom+(y_top-y_bottom)*t
            zz=hand_z0+(hand_z1-hand_z0)*t
            shape(link,f'post_{i}',(rail_x,yy,zz/2),(.045,.045,zz),YELLOW)
    else:
        run=x1-x0
        depth=run/count
        for i in range(count):
            h=height*(i+1)/count
            if sign>0:
                cx=x0+(i+.5)*depth
            else:
                cx=x1-(i+.5)*depth
            shape(link,f'tread_{i}',(cx,(y0+y1)/2,h-.04),(depth+.02,y1-y0,.08),STEEL)
            shape(link,f'riser_{i}',(cx+(sign*(-depth/2+.03)),(y0+y1)/2,h/2-.04),(.06,y1-y0,h-.08),STEEL)
        rail_y=y1-.07
        x_bottom,x_top=(x0,x1) if sign>0 else (x1,x0)
        beam(link,'handrail',(x_bottom,rail_y,hand_z0),(x_top,rail_y,hand_z1),.05,YELLOW)
        beam(link,'midrail',(x_bottom,rail_y,hand_z0*.55),(x_top,rail_y,hand_z1*.55+hand_z0*.2),.04,YELLOW)
        for i in range(count+1):
            t=i/count
            xx=x_bottom+(x_top-x_bottom)*t
            zz=hand_z0+(hand_z1-hand_z0)*t
            shape(link,f'post_{i}',(xx,rail_y,zz/2),(.045,.045,zz),YELLOW)
    # Plan inventory is pose-centered; geometry above is world-aligned in the AABB.
    INVENTORY[-1]['pose']=[(x0+x1)/2,(y0+y1)/2,0,0,0,0]


def restroom_roof_fence(link, x0, y0, x1, y1, z, height=1.05, gap_x=None):
    """Safety fence on the toilet roof; gap_x=(a,b) leaves a north-edge opening for the stairs."""
    t=.06
    # south / west / east closed runs
    for name,a,b in [
        ('fence_s',(x0+t,y0+t,z),(x1-t,y0+t,z+height)),
        ('fence_w',(x0+t,y0+t,z),(x0+t,y1-t,z+height)),
        ('fence_e',(x1-t,y0+t,z),(x1-t,y1-t,z+height)),
    ]:
        beam(link,name+'_a',a[:2]+(z+height,),b[:2]+(z+height,),.045,YELLOW)
        beam(link,name+'_b',a[:2]+(z+height*.5,),b[:2]+(z+height*.5,),.04,YELLOW)
    # north edge with stair gap
    gx0,gx1=gap_x if gap_x else (x0,x0)
    segments=[]
    if gx0>x0+.15:segments.append((x0+t,gx0))
    if gx1<x1-.15:segments.append((gx1,x1-t))
    for i,(a,b) in enumerate(segments):
        beam(link,f'fence_n_{i}_top',(a,y1-t,z+height),(b,y1-t,z+height),.045,YELLOW)
        beam(link,f'fence_n_{i}_mid',(a,y1-t,z+height*.5),(b,y1-t,z+height*.5),.04,YELLOW)
    # corner / gap posts
    posts=[(x0+t,y0+t),(x1-t,y0+t),(x0+t,y1-t),(x1-t,y1-t),(gx0,y1-t),(gx1,y1-t)]
    for i,(px,py) in enumerate(posts):
        shape(link,f'fence_post_{i}',(px,py,z+height/2),(t,t,height),YELLOW)


def wall_fan(w,name,x,y,z=4.2):
    link=model(w,name,(x,y,0,0,0,0),'wall_fans',(1.0,.18))
    shape(link,'housing',(0,0,z),(.92,.16,.92),DARK)
    shape(link,'hub',(0,-.10,z),(.13,.10),STEEL,
          rotation=(math.pi/2,0,0),cylinder=True,collision=False)
    for i in range(4):
        a=i*math.pi/2
        shape(link,f'blade_{i}',(.23*math.cos(a),-.11,z+.23*math.sin(a)),
              (.38,.035,.12),STEEL,rotation=(0,a,0),collision=False)


def roller_conveyor(w,name,x,y,yaw=0,length=2.8):
    link=model(w,name,(x,y,0,0,0,yaw),'roller_conveyors',(length,1.0))
    for side in (-1,1):
        shape(link,f'rail_{side}',(0,side*.46,.72),(length,.08,.14),GREEN)
        for end in (-1,1):
            shape(link,f'leg_{side}_{end}',(end*(length/2-.16),side*.42,.35),
                  (.07,.07,.7),STEEL)
    count=max(8,int(length/.18))
    for i in range(count):
        xx=-length/2+.12+i*(length-.24)/max(count-1,1)
        shape(link,f'roller_{i}',(xx,0,.76),(.045,.88),STEEL,
              rotation=(math.pi/2,0,0),cylinder=True)


def wrapped_product_stack(w,name,x,y,tiers,yaw=0):
    depth,width,h=PALLET['depth'],PALLET['width'],PALLET['height']
    link=model(w,name,(x,y,0,0,0,yaw),'wrapped_stock',(depth+.1,width+.1))
    total=tiers*h
    shape(link,'stack_collision',(0,0,total/2),(depth,width,total),WHITE,visual=False)
    for tier in range(tiers):
        z=tier*h
        shape(link,f'pallet_{tier}',(0,0,z+.07),(depth,width,.14),WOOD,collision=False)
        for layer in range(8):
            zz=z+.20+layer*(h-.25)/7
            shape(link,f'layer_{tier}_{layer}',(0,0,zz),
                  (depth-.04,width-.04,.08),'.78 .80 .78 1',collision=False)
        shape(link,f'wrap_{tier}',(0,0,z+h/2),(depth+.025,width+.025,h-.12),
              '.88 .89 .87 .28',collision=False,transparency=.60)


def scrap_bag(w,name,x,y):
    link=model(w,name,(x,y,0,0,0,0),'scrap_bags',(1,1))
    shape(link,'bag',(0,0,.48),(.5,.96),'.82 .82 .76 1',cylinder=True)
    shape(link,'opening',(0,0,.965),(.40,.02),WOOD,cylinder=True,collision=False)


def empty_pallet_stack(w,name,x,y,tiers=5):
    link=model(w,name,(x,y,0,0,0,0),'empty_pallets',(PALLET['depth']+.1,PALLET['width']+.1))
    h=.16*tiers
    shape(link,'stack',(0,0,h/2),(PALLET['depth'],PALLET['width'],h),WOOD)


def tube_load(link, name, z, shelf=False, scale=(1,1,1)):
    mesh='shelf_bundle' if shelf else 'core_bundle'
    dims=(1.8,1.21,.38) if shelf else (1.2,1.35,1.03)
    shape(link,name+'_collision',(0,0,z),tuple(d*s for d,s in zip(dims,scale)),visual=False)
    shape(link,name,(0,0,z),scale,KRAFT,collision=False,mesh=mesh)


def core_stack(w, name, x, y, tiers, yaw=0, kind='rear_stock'):
    """One collision box plus one visual box per tier so dense piles stay loadable."""
    depth,width,h=PALLET['depth'],PALLET['width'],PALLET['height']
    link=model(w,name,(x,y,0,0,0,yaw),kind,(depth+.1,width+.1))
    total=tiers*h
    shape(link,'stack_collision',(0,0,total/2),(depth,width,total),KRAFT,visual=False)
    for tier in range(tiers):
        z=tier*h+h/2
        shape(link,f'tier_{tier}',(0,0,z),(depth,width,h-.03),KRAFT,collision=False)
        shape(link,f'deck_{tier}',(0,0,tier*h+.07),(depth,width,.12),WOOD,collision=False)
    return link


def rack(w,name,x,y,yaw,variant):
    link=model(w,name,(x,y,0,0,0,yaw),'racks',(2.2,1.5))
    for a in [-1.02,1.02]:
        for b in [-.7,.7]:shape(link,f'post_{a}_{b}',(a,b,2.1),(.065,.065,4.2),GREEN)
        shape(link,f'plywood_end_{a}',(a,0,1.8),(.035,1.36,2.95),WOOD)
        shape(link,f'upper_cross_{a}',(a,0,4.08),(.07,1.45,.07),GREEN)
    for level,z in enumerate([.26,1.42,2.60]):
        shape(link,f'shelf_{level}',(0,0,z),(2.13,1.45,.055),WOOD)
        for b in [-.72,.72]:shape(link,f'frame_{level}_{b}',(0,b,z-.055),(2.16,.065,.11),GREEN)
        if (variant+level)%4 != 0:
            tube_load(link,f'tubes_{level}',z+.25,shelf=True,scale=(1,.92,1))
    for a in [-.85,.85]:
        for b in [-.56,.56]:shape(link,f'caster_{a}_{b}',(a,b,.12),(.1,.07),DARK,rotation=(math.pi/2,0,0),cylinder=True)
    return link


def trolley(w,name,x,y,yaw,variant='dark'):
    link=model(w,name,(x,y,0,0,0,yaw),'trolleys',(1.4,1.5))
    # Open frames are mostly hollow at the DePHAN slice (~1.95 m); keep low posts only.
    for a in [-.66,.66]:
        for b in [-.70,.70]:
            shape(link,f'frame_{a}_{b}',(a,b,0.72),(.045,.045,1.42),STEEL)
            shape(link,f'frame_upper_{a}_{b}',(a,b,2.2),(.045,.045,1.76),STEEL,collision=False)
        if variant=='dark':
            shape(link,f'panel_{a}',(a,0,1.6),(.025,1.38,2.95),DARK,collision=False)
    shape(link,'deck',(0,0,.23),(1.4,1.5,.06),WOOD)
    if variant=='vertical':
        for i in range(11):
            shape(link,f'vertical_core_{i}',(0,-.62+i*.12,1.55),(1,1,1.25),KRAFT,
                  rotation=(0,-math.pi/2,0),mesh='single_core',collision=False)
        shape(link,'vertical_load_collision',(0,0,0.95),(.14,1.4,1.75),visual=False)
        shape(link,'retainer',(0,-.75,1.25),(1.4,.06,.12),STEEL,collision=False)
    elif variant=='dark':
        for z in [.85,1.95]:tube_load(link,f'load_{z}',z)
    else:
        for z in [1.25,2.3]:shape(link,f'empty_shelf_{z}',(0,0,z),(1.4,1.5,.04),STEEL)
    for a in [-.55,.55]:
        for b in [-.60,.60]:shape(link,f'wheel_{a}_{b}',(a,b,.11),(.1,.065),DARK,rotation=(math.pi/2,0,0),cylinder=True)


def paper_roll(w,name,x,y,radius,thickness,yaw):
    link=model(w,name,(x,y,0,0,0,yaw),'paper_rolls',(thickness,2*radius))
    shape(link,'roll',(0,0,radius),(thickness,radius,radius),KRAFT,mesh='paper_roll',collision=False)
    shape(link,'roll_collision',(0,0,radius),(radius,thickness),cylinder=True,rotation=(0,math.pi/2,0),visual=False)
    for sign in [-1,1]:shape(link,f'chock_{sign}',(0,sign*radius*.65,.075),(thickness+.14,.17,.15),WOOD)


def straight_tube_machine(w,name,x,y,yaw=0,length=7.2):
    """Straight core-winding bed: mandrels in one line, no angled transfer."""
    link=model(w,name,(x,y,0,0,0,yaw),'machines',(length,1.9))
    shape(link,'bed',(0,0,.32),(length,1.35,.32),GREEN)
    n=max(5,int(length/.72))
    span=length-1.0
    for i in range(n):
        a=-span/2+i*span/max(n-1,1)
        shape(link,f'post_{i}',(a,.52,1.25),(.07,.07,2.2),GREEN)
        shape(link,f'mandrel_{i}',(a,0,1.05),(.08,1.25),STEEL,rotation=(0,math.pi/2,0),cylinder=True)
        shape(link,f'disc_{i}',(a,-.58,1.05),(.26,.05),KRAFT,rotation=(0,math.pi/2,0),cylinder=True)
    shape(link,'drive',(length/2-.45,.15,.95),(.7,.85,1.9),'.28 .38 .34 1')
    shape(link,'panel',(length/2-.45,.58,1.25),(.06,.4,.3),'.68 .11 .07 1',collision=False)


def machine(w,name,x,y,yaw):
    link=model(w,name,(x,y,0,0,0,yaw),'machines',(3.2,2.2))
    for a in [-1.4,1.4]:
        for b in [-.8,.8]:shape(link,f'leg_{a}_{b}',(a,b,.7),(.12,.12,1.4),GREEN)
    shape(link,'chassis',(0,0,.55),(3,.95,.65),GREEN)
    shape(link,'feed_table',(0,-.5,1.25),(2.9,1.25,.08),STEEL,rotation=(.2,0,0))
    for yoff in [.1,.45,.8]:shape(link,f'roller_{yoff}',(0,yoff,1.4),(.08,2.8),STEEL,rotation=(0,math.pi/2,0),cylinder=True)
    shape(link,'control_box',(1.35,.55,1.5),(.40,.45,.9),'.62 .10 .06 1')
    shape(link,'screen',(1.35,.312,1.65),(.2,.01,.15),'.12 .18 .18 1',collision=False)
    beam(link,'inclined_hood',(-1.3,.85,1.5),(-1.3,.3,2),.065,GREEN)
    beam(link,'inclined_hood2',(1.3,.85,1.5),(1.3,.3,2),.065,GREEN)
    shape(link,'hood',(0,.55,1.75),(2.6,.8,.04),WOOD,rotation=(.60,0,0))
    # Open waste bin in front, rather than a solid generic machine block.
    shape(link,'bin_bottom',(0,-1.65,.15),(1.8,.9,.06),DARK)
    for a in [-.9,.9]:shape(link,f'bin_end_{a}',(a,-1.65,.43),(.05,.9,.6),DARK)
    for b in [-2.1,-1.2]:shape(link,f'bin_side_{b}',(0,b,.43),(1.8,.05,.6),DARK)


def unwinder(w,name,x,y,yaw):
    link=model(w,name,(x,y,0,0,0,yaw),'unwinders',(3.4,2.3))
    shape(link,'bed',(0,0,.12),(3.4,2.3,.16),GREEN)
    for i in range(9):
        a=-1.5+i*.375
        shape(link,f'upright_{i}',(a,.95,1.65),(.045,.07,3.1),GREEN)
        shape(link,f'roll_{i}',(a,0,.94),(.15,.78,.78),KRAFT,mesh='paper_roll',collision=False)
        shape(link,f'roll_collision_{i}',(a,0,.94),(.78,.15),GREEN,cylinder=True,rotation=(0,math.pi/2,0),visual=False)
        beam(link,f'arm_{i}',(a,1,.4),(a,-.8,.4),.045,GREEN)
    shape(link,'top_header',(0,.95,3.18),(3.4,.08,.08),GREEN)


def chambers(w,cfg):
    c=cfg['chambers'];start=c['start_x'];pitch=c['pitch'];depth=c['depth'];h=c['height']
    dw=min(c['door_width'],pitch-.16);side=max((pitch-dw)/2,.04)
    for i in range(c['count']):
        x=start+pitch*(i+.5)
        link=model(w,f'heating_chamber_{i}',(x,depth/2,0,0,0,0),'chambers',(pitch,depth))
        for a in [-pitch/2,pitch/2]:shape(link,f'partition_{a}',(a,0,h/2),(.08,depth,h),WHITE)
        shape(link,'back',(0,-depth/2,h/2),(pitch,.12,h),WHITE)
        for sign in [-1,1]:
            shape(link,f'front_{sign}',(sign*(dw/2+side/2),depth/2,h/2),(side,.12,h),WHITE)
            shape(link,f'jamb_{sign}',(sign*(dw/2+.04),depth/2+.08,h/2),(.08,.12,h),STEEL)
        shape(link,'lintel',(0,depth/2,h-.12),(dw,.12,.24),WHITE)
        if i not in c['open_indices']:
            shape(link,'closed_door',(0,depth/2+.02,h/2-.05),(dw,.07,h-.2),WHITE)
            for k,z in enumerate((.4,.9,1.4,1.9,2.4)):
                if z<h-.2:shape(link,f'seam_{k}',(0,depth/2+.06,z),(dw,.01,.02),STEEL,collision=False)
        else:
            shape(link,'raised_door',(0,depth/2+.03,h-.18),(dw,.08,.28),WHITE)
        for sign in [-1,1]:
            shape(link,f'air_duct_{sign}',(sign*(pitch/2-.06),-.1,h/2),(.08,depth-.35,h-.25),'.25 .29 .27 1')
            shape(link,f'guide_rail_{sign}',(sign*(pitch/2-.22),0,.04),(.04,depth,.07),STEEL)
        shape(link,'ceiling',(0,0,h+.04),(pitch,depth,.08),WHITE)
    duct=model(w,'chamber_extraction',(0,0,0,0,0,0))
    shape(duct,'main_duct',(start+c['count']*pitch/2,depth-.45,h+.32),(c['count']*pitch,.5,.4),STEEL)


def safety_cell(w,cfg):
    x,y,dx,dy=cfg['robot_cell']
    open_side=cfg.get('robot_fence_open','-y')
    link=model(w,'robot_safety_cell',(x,y,0,0,0,0),'robot_cell',(dx,dy))
    # Visual welded-wire fence, single collision slab per side for navigation.
    # The south side stays open so wheeled pallets can enter the two bays.
    for axis,span,offset in [('x',dx,dy/2),('y',dy,dx/2)]:
        for sign in [-1,1]:
            side=('-y' if sign<0 else '+y') if axis=='x' else ('-x' if sign<0 else '+x')
            if side==open_side:
                continue
            center=(0,sign*offset,1.15) if axis=='x' else (sign*offset,0,1.15)
            size=(span,.04,2.3) if axis=='x' else (.04,span,2.3)
            shape(link,f'fence_collision_{axis}_{sign}',center,size,visual=False)
            for i in range(int(span/.22)+1):
                u=-span/2+i*span/int(span/.22)
                xyz=(u,sign*offset,1.15) if axis=='x' else (sign*offset,u,1.15)
                shape(link,f'wire_{axis}_{sign}_{i}',xyz,(.012,.012,2.25),DARK,collision=False)
            for z in [.25,.65,1.05,1.45,1.85,2.25]:
                xyz=(0,sign*offset,z) if axis=='x' else (sign*offset,0,z)
                size=(span,.014,.014) if axis=='x' else (.014,span,.014)
                shape(link,f'wire_h_{axis}_{sign}_{z}',xyz,size,DARK,collision=False)
            for u in [-span/2,0,span/2]:
                xyz=(u,sign*offset,1.2) if axis=='x' else (sign*offset,u,1.2)
                shape(link,f'post_{axis}_{sign}_{u}',xyz,(.075,.075,2.4),YELLOW)
    # Shifted north so the south conveyor bay can become two pallet places.
    rx,ry=-.35,.65
    shape(link,'robot_pedestal',(rx,ry,.55),(1,1,1.1),STEEL)
    shape(link,'robot_base',(rx,ry,1.25),(.38,.3),YELLOW,cylinder=True)
    beam(link,'upper_arm',(rx,ry,1.4),(rx+.45,ry,2.7),.32,YELLOW)
    beam(link,'forearm',(rx+.45,ry,2.7),(rx+1.8,ry,2.25),.25,YELLOW)
    for j,p in enumerate([(rx,ry,1.45),(rx+.45,ry,2.7),(rx+1.8,ry,2.25)]):
        shape(link,f'joint_{j}',p,(.24,.36),YELLOW,rotation=(math.pi/2,0,0),cylinder=True)
    shape(link,'gripper',(rx+1.8,ry,1.97),(.6,.4,.12),STEEL)
    yy=1.55
    for xx in [-1.9,1.9]:shape(link,f'conveyor_leg_{xx}',(xx,yy,.45),(.07,.07,.9),STEEL)
    for k in range(16):shape(link,f'conveyor_roller_{k}',(-1.9+k*.25,yy,.95),(.045,.9),STEEL,rotation=(math.pi/2,0,0),cylinder=True)

    for i,(px,py) in enumerate(cfg['robot_pallet_places']):
        place=model(w,f'robot_pallet_place_{i}',(px,py,0,0,0,0),'robot_pallet_places',(PALLET['depth']+.4,PALLET['width']+.25))
        steel_pen(place,length=PALLET['depth']+.35,width=PALLET['width']+.2,height=.85,open_side='-y')
        for sign in [-1,1]:
            shape(place,f'mark_side_{sign}',(sign*.95,0,.008),(0.04,1.3,.016),YELLOW,collision=False)


def hall(w,cfg):
    L,W,H=(cfg['hall'][k] for k in ['length','width','height'])
    link=model(w,'hall',(0,0,0,0,0,0))
    shape(link,'floor',(L/2,W/2,-.12),(L+.4,W+.4,.24),'.49 .50 .48 1')
    for name,xyz,size in [('south',(L/2,-.1,H/2),(L,.2,H)),('west',(-.1,W/2,H/2),(.2,W,H))]:
        shape(link,name,xyz,size,WHITE)
    entrances=[]
    for key in ('left','right'):
        value=cfg['north_entrances'].get(key)
        if value and len(value)==2:
            x0,x1=max(0,float(value[0])),min(L,float(value[1]))
            if x1>x0:
                entrances.append((x0,x1))
    entrances.sort()
    wall_segments=[];cursor=0.0
    for x0,x1 in entrances:
        if x0>cursor:wall_segments.append((cursor,x0))
        cursor=max(cursor,x1)
    if cursor<L:wall_segments.append((cursor,L))
    for i,(x0,x1) in enumerate(wall_segments):
        shape(link,f'north_{i}',((x0+x1)/2,W+.1,H/2),(x1-x0,.2,H),WHITE)
    for i,(x0,x1) in enumerate(entrances):
        width=x1-x0
        shape(link,f'north_entry_lintel_{i}',((x0+x1)/2,W+.1,6.5),(width,.2,H-4.5),WHITE)
        for x in [x0,x1]:shape(link,f'north_entry_jamb_{i}_{x}',(x,W+.02,2.25),(.16,.3,4.5),STEEL)
    east=cfg.get('east_entrance') or {}
    ey=east.get('y')
    if ey and len(ey)==2:
        y0,y1=max(0,float(ey[0])),min(W,float(ey[1]))
    else:
        y0=y1=0
    east_segments=[(0,y0),(y1,W)] if y1>y0 else [(0,W)]
    for i,(a,b) in enumerate(east_segments):
        if b>a:shape(link,f'east_{i}',(L+.1,(a+b)/2,H/2),(.2,b-a,H),WHITE)
    if y1>y0:
        width=y1-y0
        shape(link,'east_entry_lintel',(L+.1,(y0+y1)/2,6.5),(.2,width,H-4.5),WHITE)
        for y in (y0,y1):
            shape(link,f'east_entry_jamb_{y}',(L+.02,y,2.25),(.3,.16,4.5),STEEL)
    # Roof is visible to GPU lidar. Only the review overview camera masks bit 2.
    shape(link,'roof',(L/2,W/2,H+.1),(L,W,.2),WHITE)
    node(link.find("visual[@name='roof_visual']"),'visibility_flags','2')
    shape(link,'blue_wall_base_south',(L/2,.02,.6),(L,.025,1.2),'.16 .25 .38 1',collision=False)
    for i,(x0,x1) in enumerate(wall_segments):
        shape(link,f'blue_wall_base_north_{i}',((x0+x1)/2,W-.02,.6),(x1-x0,.025,1.2),'.16 .25 .38 1',collision=False)
    beam_pitch=float((cfg.get('measured') or {}).get('beam_pitch_m',6))
    x=beam_pitch
    while x<L-0.4:
        for y in [.20,W-.20]:
            shape(link,f'column_{x}_{y}',(x,y,H/2),(.3,.3,H),WHITE)
            shape(link,f'window_{x}_{y}',(x-beam_pitch*.45,y,6.9),(beam_pitch*.78,.04,1.1),'.73 .84 .87 1',collision=False)
        shape(link,f'truss_lower_{x}',(x,W/2,H-1.0),(.09,W,.09),WHITE,collision=False)
        for j in range(10):
            ya=j*W/10;yb=(j+1)*W/10
            beam(link,f'truss_diag_{x}_{j}',(x,ya,H-(1 if j%2==0 else .2)),(x,yb,H-(.2 if j%2==0 else 1)),.065,WHITE,collision=False)
        for yy in [6,15,24]:shape(link,f'luminaire_{x}_{yy}',(x,yy,H-1.1),(1.1,.24,.06),'1 1 .95 1',collision=False)
        x+=beam_pitch
    # Sparse entry area; confirmed fixed objects are added by static_plan().
    shape(link,'entry_gate',(.025,15,2.4),(.03,5.2,4.8),'.51 .55 .56 1',collision=False)
    for z in [.6,1.2,1.8,2.4,3,3.6,4.2]:shape(link,f'entry_seam_{z}',(.05,15,z),(.02,5.2,.025),STEEL,collision=False)


def extras(w):
    # Open cardboard cubbies in the east work bay.
    link=model(w,'cardboard_cubbies',(71,5.1,0,0,0,0),'cubbies',(2.4,.65))
    for z in [0,.6,1.2,1.8,2.4]:shape(link,f'horizontal_{z}',(0,0,z+.03),(2.4,.65,.04),WOOD)
    for x in [-1.2,-.4,.4,1.2]:shape(link,f'vertical_{x}',(x,0,1.2),(.04,.65,2.4),WOOD)
    shape(link,'back',(0,.32,1.2),(2.4,.03,2.4),WOOD)
    for i,(x,y) in enumerate([(19,17),(22,21.8)]):
        scrap_bag(w,f'bulk_scrap_bag_{i}',x,y)
    for i,(x,y) in enumerate([(18.5,8),(77.2,4.6)]):
        empty_pallet_stack(w,f'empty_pallet_stack_{i}',x,y,6)
    link=model(w,'control_cabinet',(34.2,4,0,0,0,0),'cabinet',(.5,1.4))
    shape(link,'cabinet',(0,0,1.1),(.5,1.4,2.2),WHITE)
    shape(link,'display',(-.26,0,1.5),(.02,.3,.22),'.10 .2 .2 1',collision=False)
    for i,x in enumerate([67.3,69.6,74.2,76.6]):
        carton_stack(w,f'east_work_box_{i}',x,1.15,0,tiers=2+i%3)


def north_wall_boxes(w,cfg):
    spec=cfg.get('north_wall_boxes') or {}
    y=float(spec.get('y',29.35))
    pitch=float(spec.get('pitch',2.4))
    x0,x1=float(spec.get('x_start',9)),float(spec.get('x_end',94))
    skips=spec.get('skip_ranges',[])
    removed=cfg.get('remove_aabbs') or []
    i=0
    x=x0
    while x<=x1+1e-6:
        if any(a-pitch*.4<=x<=b+pitch*.4 for a,b in skips) or any(in_aabb(x,y,a,b) for a,b in removed):
            x+=pitch
            continue
        carton_stack(w,f'north_wall_box_{i}',x,y,0,tiers=2+i%3)
        i+=1
        x+=pitch


def cheap_paper_spool(w,name,x,y,radius=0.55,length=1.15):
    """Low-cost north-wall spool: one cylinder, no mesh assets."""
    # Tight footprint so the Y=26–28 aisle stays clear of the wall row.
    link=model(w,name,(x,y,0,0,0,0),'paper_rolls',(length,radius+.15))
    shape(link,'spool',(0,0,radius),(radius,length),KRAFT,
          cylinder=True,rotation=(0,math.pi/2,0))


def north_wall_rolls(w,cfg):
    spec=cfg.get('north_wall_rolls') or {}
    if not spec:return
    y=float(spec.get('y',29.15))
    pitch=float(spec.get('pitch',2.8))
    radius=float(spec.get('radius',0.55))
    length=float(spec.get('length',1.15))
    x0,x1=float(spec.get('x_start',13)),float(spec.get('x_end',90))
    skips=list(spec.get('skip_ranges') or [])
    # Keep the north door clear.
    left=cfg.get('north_entrances',{}).get('left')
    if left and len(left)==2:skips.append([float(left[0]),float(left[1])])
    removed=cfg.get('remove_aabbs') or []
    i=0;x=x0
    while x<=x1+1e-6:
        if any(a-pitch*.45<=x<=b+pitch*.45 for a,b in skips) or any(in_aabb(x,y,a,b) for a,b in removed):
            x+=pitch;continue
        cheap_paper_spool(w,f'north_wall_roll_{i}',x,y,radius,length)
        i+=1;x+=pitch


def work_annex(w,cfg):
    """NW work annex zone with simple booth cabins (keeps north aisle open)."""
    annex=cfg.get('work_annex') or {}
    if not annex:return
    bounds=annex.get('bounds')
    if bounds:
        x0,y0,x1,y1=bounds
        mark=model(w,'work_annex_zone',(0,0,0,0,0,0),'work_annex',(x1-x0,y1-y0))
        INVENTORY[-1]['pose']=[(x0+x1)/2,(y0+y1)/2,0,0,0,0]
        for name,xyz,dims in [
            ('north',((x0+x1)/2,min(y1,25.8),.006),(x1-x0,.06,.012)),
            ('south',((x0+x1)/2,y0,.006),(x1-x0,.06,.012)),
            ('east',(x1,(y0+min(y1,25.8))/2,.006),(.06,min(y1,25.8)-y0,.012)),
            ('west',(x0,(y0+min(y1,25.8))/2,.006),(.06,min(y1,25.8)-y0,.012)),
        ]:
            shape(mark,name,xyz,dims,YELLOW,collision=False)
    for i,booth in enumerate(annex.get('booths') or []):
        bx0,by0,bx1,by1=booth['bounds']
        h=float(booth.get('height',3.0))
        link=model(w,f'work_booth_{i}',(0,0,0,0,0,0),'work_annex',(bx1-bx0,by1-by0))
        INVENTORY[-1]['pose']=[(bx0+bx1)/2,(by0+by1)/2,0,0,0,0]
        # Three walls + roof; south face open as doorway.
        for name,xyz,dims in [
            ('west',(bx0+.08,(by0+by1)/2,h/2),(.16,by1-by0,h)),
            ('east',(bx1-.08,(by0+by1)/2,h/2),(.16,by1-by0,h)),
            ('north',((bx0+bx1)/2,by1-.08,h/2),(bx1-bx0,.16,h)),
        ]:
            shape(link,name,xyz,dims,'.72 .74 .70 1')
        # South wall with door gap.
        door_w=min(1.1,bx1-bx0-.4)
        mid=(bx0+bx1)/2
        left_w=max(.2,mid-door_w/2-bx0)
        right_w=max(.2,bx1-(mid+door_w/2))
        shape(link,'south_left',(bx0+left_w/2,by0+.08,h/2),(left_w,.16,h),'.72 .74 .70 1')
        shape(link,'south_right',(bx1-right_w/2,by0+.08,h/2),(right_w,.16,h),'.72 .74 .70 1')
        shape(link,'lintel',(mid,by0+.08,h-.25),(door_w,.16,.5),'.72 .74 .70 1')
        shape(link,'roof',((bx0+bx1)/2,(by0+by1)/2,h+.05),(bx1-bx0,by1-by0,.1),'.62 .64 .60 1')
        shape(link,'window',((bx0+bx1)/2,by1-.12,1.6),(min(1.6,bx1-bx0-.5),.04,.7),'.55 .72 .82 1',collision=False)


def static_plan(w,cfg):
    """Known plan footprints take priority over the earlier video-only layout."""
    plan=cfg['static_plan']
    x0,y0,x1,y1=plan['restroom']['bounds'];h=plan['restroom']['height']
    link=model(w,'restroom_block',(0,0,0,0,0,0),'restroom',(x1-x0,y1-y0))
    # Inventory uses the footprint centre, while the geometry below is world-aligned.
    INVENTORY[-1]['pose']=[(x0+x1)/2,(y0+y1)/2,0,0,0,0]
    for name,xyz,dims in [('west',(x0+.08,(y0+y1)/2,h/2),(.16,y1-y0,h)),('east',(x1-.08,(y0+y1)/2,h/2),(.16,y1-y0,h)),('back',((x0+x1)/2,y0+.08,h/2),(x1-x0,.16,h))]:
        shape(link,name,xyz,dims,WHITE)
    y_n=y1-.08
    shape(link,'front_left',(4.05,y_n,h/2),(8.1,.16,h),WHITE)
    shape(link,'front_right',(10.55,y_n,h/2),(2.9,.16,h),WHITE)
    shape(link,'lintel',(8.6,y_n,2.7),(1,.16,1),WHITE)
    shape(link,'door',(8.6,y1-.07,1.1),(.98,.07,2.2),'.32 .43 .48 1')
    shape(link,'roof',((x0+x1)/2,(y0+y1)/2,h+.05),(x1-x0,y1-y0,.1),WHITE)
    stair_cfg=plan.get('toilet_stairs')
    if stair_cfg:
        sb=stair_cfg['bounds']
        stairs(w,'toilet_stairs',sb,float(stair_cfg.get('height',2.4)),
               ascend=stair_cfg.get('ascend','+y'))
        restroom_roof_fence(link,x0,y0,x1,y1,h+.1,height=1.05,gap_x=(sb[0],sb[2]))
    else:
        restroom_roof_fence(link,x0,y0,x1,y1,h+.1,height=1.05)
    # Tube assembly machine restored at its original position.
    link=model(w,'fixed_machine_outline',(0,0,0,0,0,0),'fixed_machine',(6.7,10.5))
    INVENTORY[-1]['pose']=[15.15,17.25,0,0,0,0]
    shape(link,'main_bed',(16.1,18.9,.35),(3.5,7.0,.35),GREEN)
    shape(link,'transfer_bed',(14.8,14.9,.35),(4.8,1.5,.35),GREEN,rotation=(0,0,.72))
    for i in range(9):
        y=16.0+i*.72
        shape(link,f'mandrel_post_{i}',(15.2,y,1.45),(.07,.07,2.55),GREEN)
        shape(link,f'mandrel_{i}',(16.0,y,1.25),(.09,1.55),STEEL,
              rotation=(0,math.pi/2,0),cylinder=True)
        shape(link,f'paper_disc_{i}',(16.75,y,1.25),(.28,.06),KRAFT,
              rotation=(0,math.pi/2,0),cylinder=True)
    for i in range(8):
        t=i/7
        x=12.9+t*3.7
        y=13.0+t*3.7
        shape(link,f'transfer_roller_{i}',(x,y,.72),(.06,1.2),STEEL,
              rotation=(math.pi/2,0,.72),cylinder=True)
    shape(link,'drive_cabinet',(17.3,21.3,1.05),(.75,.9,2.1),'.28 .38 .34 1')
    shape(link,'control_panel',(17.7,21.3,1.35),(.06,.42,.32),
          '.68 .11 .07 1',collision=False)
    # The workspace is a floor region, not a solid obstacle.
    x0,y0,x1,y1=plan['work_area']['bounds']
    link=model(w,'work_area_marking',(0,0,0,0,0,0))
    for name,xyz,dims in [('north',((x0+x1)/2,y1,.006),(x1-x0,.05,.012)),('west',(x0,(y0+y1)/2,.006),(.05,y1-y0,.012))]:
        shape(link,name,xyz,dims,YELLOW,collision=False)
    x0,y0,x1,y1=plan['buffer_bounds']
    depth=y1-y0-.15
    height=float(cfg.get('warming_staging',{}).get('pen_height_m',5.0))
    chambers=cfg['chambers']
    pitch=float(chambers['pitch'])
    pen_count=int((cfg.get('warming_staging') or {}).get('pen_count',6))
    # Six oven-width pens opposite the first chambers; open to the south aisle.
    x_start=float(chambers['start_x'])
    for i in range(pen_count):
        x=x_start+(i+.5)*pitch
        y=(y0+y1)/2
        pen_len=pitch-.06
        link=model(w,f'pallet_buffer_{i}',(x,y,0,0,0,0),'buffers',(pen_len,depth))
        steel_pen(link,length=pen_len,width=depth,height=height,open_side='-y',
                  plywood=False,solid_collision=False)
        # Tall wrapped pallet stack filling most of the bay (photo: high loads in pens).
        tiers=3+(i%2)
        stack_h=tiers*PALLET['height']
        shape(link,'stack_collision',(0,.15,stack_h/2),(PALLET['depth'],PALLET['width'],stack_h),WHITE,visual=False)
        for tier in range(tiers):
            z=tier*PALLET['height']
            shape(link,f'pallet_{tier}',(0,.15,z+.07),(PALLET['depth'],PALLET['width'],.14),WOOD,collision=False)
            for layer in range(8):
                zz=z+.20+layer*(PALLET['height']-.25)/7
                shape(link,f'layer_{tier}_{layer}',(0,.15,zz),
                      (PALLET['depth']-.04,PALLET['width']-.04,.08),'.78 .80 .78 1',collision=False)
            shape(link,f'wrap_{tier}',(0,.15,z+PALLET['height']/2),
                  (PALLET['depth']+.025,PALLET['width']+.025,PALLET['height']-.12),
                  '.88 .89 .87 .28',collision=False,transparency=.60)
    for bounds in plan.get('extra_work_areas') or []:
        a0,b0,a1,b1=bounds
        mark=model(w,f'work_area_marking_{a0:.0f}',(0,0,0,0,0,0))
        for name,xyz,dims in [('north',((a0+a1)/2,b1,.006),(a1-a0,.05,.012)),('west',(a0,(b0+b1)/2,.006),(.05,b1-b0,.012)),('east',(a1,(b0+b1)/2,.006),(.05,b1-b0,.012)),('south',((a0+a1)/2,b0,.006),(a1-a0,.05,.012))]:
            shape(mark,name,xyz,dims,YELLOW,collision=False)


def world_base():
    sdf=E.Element('sdf',version='1.9');w=node(sdf,'world',name='bs')
    # This world has ~1500 collision primitives. A 1 ms step runs far below
    # realtime and makes teleop look like start-stop motion; 5 ms still gives
    # the physical drive controller 200 simulation updates per second.
    # The BS world has many static collision primitives.  A 100 Hz physics
    # loop is sufficient for the slow forklift while leaving enough CPU time
    # for GPU lidar frames, preventing visible stop-go motion.
    physics=node(w,'physics',name='10ms',type='ignored')
    node(physics,'max_step_size','.01')
    node(physics,'real_time_factor','1')
    for system,filename in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster'),('Sensors','sensors'),('Imu','imu')]:
        p=node(w,'plugin',filename=f'ignition-gazebo-{filename}-system',name=f'ignition::gazebo::systems::{system}')
        if system=='Sensors':node(p,'render_engine','ogre2')
    # The upward camera sees the underside of the roof.  A downward-only sun
    # leaves that surface lit solely by ambient light and therefore completely
    # flat.  Keep one shadow-free directional light, but aim it upward like
    # reflected factory lighting; this adds shape without another render pass.
    scene=node(w,'scene');node(scene,'ambient','.40 .41 .42 1');node(scene,'background','.75 .81 .86 1');node(scene,'shadows','false')
    light=node(w,'light',name='ceiling_fill',type='directional');node(light,'pose','0 0 2 0 0 0');node(light,'diffuse','.72 .69 .62 1');node(light,'direction','-.22 .12 1');node(light,'cast_shadows','false')
    gui=node(w,'gui',fullscreen='0');p=node(gui,'plugin',filename='GzScene3D',name='3D View')
    settings=node(p,'ignition-gui');node(settings,'title','3D View');node(settings,'property','false',type='bool',key='showTitleBar');node(settings,'property','docked',type='string',key='state')
    node(p,'engine','ogre2');node(p,'scene','scene');node(p,'camera_pose','6 9 3 0 .03 0')
    return sdf,w


def in_aabb(x,y,a,b):
    x0,x1=sorted((a[0],b[0])); y0,y1=sorted((a[1],b[1]))
    return x0<=x<=x1 and y0<=y<=y1


def grid_axes(spec):
    if 'dx' in spec:
        xs=[]; x=float(spec['x0'])
        while x<=float(spec['x1'])+1e-9:
            xs.append(round(x,3)); x+=float(spec['dx'])
        ys=[]; y=float(spec['y0'])
        while y<=float(spec['y1'])+1e-9:
            ys.append(round(y,3)); y+=float(spec['dy'])
        return xs,ys
    return spec['x'],spec['y']


def _machine_keepouts(cfg):
    keep=[]
    for m in cfg.get('straight_machines') or []:
        length=m[3] if len(m)>3 else 7.2
        keep.append((m[0]-length/2-0.35,m[1]-1.35,m[0]+length/2+0.35,m[1]+1.35))
    for m in cfg.get('machines') or []:
        keep.append((m[0]-2.2,m[1]-1.6,m[0]+2.2,m[1]+1.6))
    return keep


def _rotation(roll, pitch, yaw, point):
    """Apply SDF roll-pitch-yaw (Rz * Ry * Rx) to a point."""
    x, y, z = point
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = x, cr*y-sr*z, sr*y+cr*z
    x, y, z = cp*x+sp*z, y, -sp*x+cp*z
    return cy*x-sy*y, sy*x+cy*y, z


def _transform(point, *poses):
    """Apply SDF poses from the innermost element out to the world."""
    for pose in poses:
        point = _rotation(*pose[3:], point)
        point = tuple(point[i] + pose[i] for i in range(3))
    return tuple(point)


def _primitive_triangles(item, link_pose, model_pose):
    pose = tuple(map(float, (item.findtext('pose') or '0 0 0 0 0 0').split()))
    box = item.find('geometry/box/size')
    cylinder = item.find('geometry/cylinder')
    triangles = []
    if box is not None:
        sx, sy, sz = (float(v)/2 for v in box.text.split())
        points = [
            (-sx,-sy,-sz),(sx,-sy,-sz),(sx,sy,-sz),(-sx,sy,-sz),
            (-sx,-sy,sz),(sx,-sy,sz),(sx,sy,sz),(-sx,sy,sz),
        ]
        faces = [
            (0,2,1),(0,3,2),(4,5,6),(4,6,7),
            (0,1,5),(0,5,4),(1,2,6),(1,6,5),
            (2,3,7),(2,7,6),(3,0,4),(3,4,7),
        ]
        points = [_transform(p, pose, link_pose, model_pose) for p in points]
        triangles.extend(tuple(points[i] for i in face) for face in faces)
    elif cylinder is not None:
        radius = float(cylinder.findtext('radius'))
        half = float(cylinder.findtext('length'))/2
        sides = 10
        points = []
        for z in (-half, half):
            points.extend(
                (radius*math.cos(2*math.pi*i/sides),
                 radius*math.sin(2*math.pi*i/sides), z)
                for i in range(sides))
        points = [_transform(p, pose, link_pose, model_pose) for p in points]
        for i in range(sides):
            j = (i+1) % sides
            triangles.extend([
                (points[i],points[j],points[sides+j]),
                (points[i],points[sides+j],points[sides+i]),
                (points[0],points[j],points[i]),
                (points[sides],points[sides+i],points[sides+j]),
            ])
    return triangles


def batch_static_visuals(w, mesh_dir, tile_size=1000.0):
    """Batch opaque primitive visuals by material and world-space tile.

    Collision elements are never visited or changed.  Existing meshes,
    transparent visuals and visibility-masked visuals remain individual.
    Boxes and cylinders are converted to triangles and grouped into a small
    number of material meshes.  This is important for GPU lidars, which scan
    the full 360-degree scene and otherwise pay per-object traversal overhead.
    """
    groups = {}
    for model_node in list(w.findall('model')):
        if model_node.findtext('static', 'false').strip().lower() != 'true':
            continue
        model_pose = tuple(map(
            float, (model_node.findtext('pose') or '0 0 0 0 0 0').split()))
        for link in model_node.findall('link'):
            link_pose = tuple(map(
                float, (link.findtext('pose') or '0 0 0 0 0 0').split()))
            for visual in list(link.findall('visual')):
                # Keep custom visibility masks (notably the hall roof) intact.
                if visual.find('visibility_flags') is not None:
                    continue
                # Transparency changes blending/culling semantics; do not batch.
                if float(visual.findtext('transparency') or 0) > 0.0:
                    continue
                # Existing authored meshes stay untouched.  Primitive boxes
                # and cylinders have exact deterministic triangulation here.
                if (visual.find('geometry/box') is None and
                        visual.find('geometry/cylinder') is None):
                    continue
                color = visual.findtext('material/diffuse') or WHITE
                triangles = _primitive_triangles(visual, link_pose, model_pose)
                if triangles:
                    points = [point for triangle in triangles for point in triangle]
                    center = tuple(sum(point[i] for point in points) / len(points)
                                   for i in range(3))
                    # Horizontal tiles preserve view culling while avoiding a
                    # separate draw mesh for every shelf height.
                    tile = tuple(math.floor(center[i] / tile_size) for i in range(2))
                    key = (color, tile)
                    groups.setdefault(key, []).extend(triangles)
                    link.remove(visual)
    for old in Path(mesh_dir).glob('scene_batch_*.dae'):
        old.unlink()
    if not groups:
        return {}
    batch_model = node(w, 'model', name='bs_visual_batches')
    node(batch_model, 'static', 'true')
    batch_link = node(batch_model, 'link', name='body')
    counts = {}
    for i, ((color, tile), triangles) in enumerate(sorted(groups.items())):
        mesh_name = f'scene_batch_{i:03}'
        counts[mesh_name] = triangle_mesh(
            Path(mesh_dir)/(mesh_name+'.dae'), triangles, mesh_id=mesh_name)
        shape(
            batch_link, mesh_name, (0,0,0), (1,1,1), color,
            collision=False, mesh=mesh_name)
    return counts


def scatter_clutter(w,cfg):
    n=0
    machine_keep=_machine_keepouts(cfg)
    stair= (cfg.get('static_plan') or {}).get('toilet_stairs') or {}
    sb=stair.get('bounds')
    stair_keep=[(sb[0]-.3,sb[1]-.3,sb[2]+.3,sb[3]+.3)] if sb else []
    for region in cfg.get('clutter_regions') or []:
        x0,y0,x1,y1=region['bounds']
        gx=float(region.get('gx',1.28)); gy=float(region.get('gy',1.18))
        style=region.get('style','mixed')
        ix=0; x=x0+.55
        while x<x1-.45:
            iy=0; y=y0+.45
            while y<y1-.4:
                if any(kx0<=x<=kx1 and ky0<=y<=ky1 for kx0,ky0,kx1,ky1 in machine_keep+stair_keep):
                    iy+=1; y+=gy; continue
                kind=(ix*3+iy*2+n)%5
                name=f"clutter_{region.get('tag','x')}_{n}"
                if style=='machine_bay':
                    # boxes, bags, bobbins/reels, tall pallets around work machines
                    if kind==0:carton_stack(w,name,x,y,0,tiers=2+((ix+iy)%3))
                    elif kind==1:scrap_bag(w,name,x,y)
                    elif kind==2:core_stack(w,name,x,y,3+(ix+iy)%2,0)
                    elif kind==3:empty_pallet_stack(w,name,x,y,4+(ix%3))
                    else:paper_roll(w,name,x,y,.45+.1*(ix%3),.55+.1*(iy%2),(ix%2)*math.pi/2)
                elif kind==0:carton_stack(w,name,x,y,0,tiers=1+((ix+iy)%4))
                elif kind==1:scrap_bag(w,name,x,y)
                elif kind==2:core_stack(w,name,x,y,2+(ix+iy)%2,0)
                elif kind==3:work_table(w,name,x,y,0)
                else:paper_roll(w,name,x,y,.55,.65,(ix%2)*math.pi/2)
                n+=1
                iy+=1; y+=gy
            ix+=1; x+=gx


def bs_details(w,cfg):
    details=cfg.get('bs_details') or cfg.get('video_details') or {}
    for i,args in enumerate(details.get('pallet_jacks') or []):
        pallet_jack(w,f'bs_pallet_jack_{i}',*args)
    for i,args in enumerate(details.get('storage_cabinets') or []):
        storage_cabinet(w,f'bs_storage_cabinet_{i}',*args)
    for i,args in enumerate(details.get('wall_fans') or []):
        wall_fan(w,f'bs_wall_fan_{i}',*args)
    for i,args in enumerate(details.get('roller_conveyors') or []):
        roller_conveyor(w,f'bs_roller_conveyor_{i}',*args)
    for i,args in enumerate(details.get('paper_rolls') or []):
        paper_roll(w,f'bs_paper_roll_{i}',*args)
    for i,args in enumerate(details.get('work_tables') or []):
        work_table(w,f'bs_work_table_{i}',*args)
    for i,args in enumerate(details.get('pallet_stacks') or []):
        core_stack(w,f'bs_pallet_stack_{i}',args[0],args[1],args[2],
                   args[3] if len(args)>3 else 0)


def pallet_rows(w,cfg):
    for r,region in enumerate(cfg.get('pallet_row_regions') or []):
        dx=PALLET['depth']+float(region.get('gap_x',.22))
        dy=PALLET['width']+float(region.get('gap_y',.18))
        x0,y0,x1,y1=region['bounds']
        ix=0; x=x0+dx/2
        while x+dx/2<=x1+1e-6:
            iy=0; y=y0+dy/2
            while y+dy/2<=y1+1e-6:
                core_stack(w,f'pallet_row_{r}_{ix}_{iy}',x,y,2+(ix+iy)%2,0)
                iy+=1; y+=dy
            ix+=1; x+=dx


def place_storage_grid(w,spec,prefix,skip=True,keepout=None):
    count=0; pallets=0
    xs,ys=grid_axes(spec); keepout=keepout or []
    skip_mod=int(spec.get('skip_mod',7 if skip else 0))
    for ix,x in enumerate(xs):
        for iy,y in enumerate(ys):
            if skip_mod and (ix+2*iy)%skip_mod==0:continue
            if any(in_aabb(x,y,a,b) for a,b in keepout):continue
            tiers=3+(ix+iy)%3;yaw=(ix+iy)%2*math.pi/2
            if spec.get('wrapped_every') and (ix+iy)%int(spec['wrapped_every'])==0:
                wrapped_product_stack(w,f'{prefix}_wrapped_{count:02}',x,y,tiers,yaw)
            else:
                core_stack(w,f'{prefix}_{count:02}',x,y,tiers,yaw)
            count+=1; pallets+=tiers
    return count,pallets


def build(enable_batch=True):
    INVENTORY.clear();cfg=json.loads(CONFIG.read_text());apply_measured(cfg)
    assert cfg['hall']['width']==30 and cfg['hall']['length']>60
    asset=ROOT/'simulation/models/bs_assets'
    triangles=generate_meshes(asset/'meshes')
    (asset/'model.config').write_text('<?xml version="1.0"?><model><name>BS warehouse assets</name><version>3.0</version><sdf version="1.9">model.sdf</sdf><description>Procedural low-poly cardboard cores and paper rolls.</description></model>\n')
    (asset/'model.sdf').write_text('<?xml version="1.0"?><sdf version="1.9"><model name="bs_assets"><static>true</static><link name="asset_library"/></model></sdf>\n')
    sdf,w=world_base();hall(w,cfg);static_plan(w,cfg);chambers(w,cfg);safety_cell(w,cfg)
    ceiling_markers(w,cfg,asset)
    for row,g in enumerate(cfg['rack_groups']):
        for bay,x in enumerate(g['x']):rack(w,f'core_rack_{row}_{bay}',x,g['y'],g['yaw'],row+bay)
    storage=cfg['extended_storage'];rear_count=0;rear_pallets=0
    keepout=list(cfg.get('remove_aabbs') or [])
    for m in cfg.get('straight_machines') or []:
        length=m[3] if len(m)>3 else 7.2
        keepout.append(([m[0]-length/2-0.2,m[1]+1.2],[m[0]+length/2+0.2,m[1]-1.2]))
    n,p=place_storage_grid(w,storage,'rear_core_stack',keepout=keepout)
    rear_count+=n;rear_pallets+=p
    south=cfg.get('south_storage')
    if south:
        n,p=place_storage_grid(w,south,'south_core_stack',skip=False)
        rear_count+=n;rear_pallets+=p
    pallet_rows(w,cfg)
    scatter_clutter(w,cfg)
    bs_details(w,cfg)
    removed=cfg.get('remove_aabbs') or []
    for i,args in enumerate(cfg['paper_rolls']):
        args=list(args)
        if any(in_aabb(args[0],args[1],a,b) for a,b in removed):
            continue
        if args[1]>27:args[1]=25.0
        paper_roll(w,f'paper_roll_{i:02}',*args)
    for i,args in enumerate(cfg['machines']):machine(w,f'core_winding_machine_{i}',*args)
    for i,args in enumerate(cfg.get('straight_machines') or []):
        straight_tube_machine(w,f'straight_core_machine_{i}',args[0],args[1],args[2] if len(args)>2 else 0,args[3] if len(args)>3 else 7.2)
    for i,args in enumerate(cfg['unwinders']):unwinder(w,f'paper_unwinder_{i}',*args)
    for i,args in enumerate(cfg['trolleys']):trolley(w,f'core_trolley_{i}',*args)
    extras(w)
    work_annex(w,cfg)
    north_wall_boxes(w,cfg)
    north_wall_rolls(w,cfg)
    batch_counts = batch_static_visuals(w, asset/'meshes') if enable_batch else {}
    REFERENCE.mkdir(parents=True,exist_ok=True)
    manifest={'hall':cfg['hall'],'mesh_triangles':triangles,'batch_mesh_triangles':batch_counts,
              'batch_tile_size_m':1000.0,'models':INVENTORY,'route':cfg['route']}
    (REFERENCE/'inventory.json').write_text(json.dumps(manifest,indent=2)+'\n')
    for robot,suffix in [(False,'_empty'),(True,'')]:
        if robot:
            inc=node(w,'include');node(inc,'uri','model://flifltbot');node(inc,'name','flifltbot');node(inc,'pose',nums(cfg['spawn']))
        E.indent(sdf)
        name = 'empty.sdf' if suffix == '_empty' else 'world.sdf'
        out = ROOT / 'simulation' / 'maps' / 'bs' / name
        E.ElementTree(sdf).write(out,encoding='utf-8',xml_declaration=True)
        print(out)
    print(f'{len(INVENTORY)} objects; {rear_count} rear stacks; {rear_pallets} rear loaded pallets')


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Generate the deterministic BS world.')
    parser.add_argument('--no-batch', action='store_true',
                        help='emit the unbatched staging/reference world')
    args = parser.parse_args()
    build(enable_batch=not args.no_batch)
