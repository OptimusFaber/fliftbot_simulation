#!/usr/bin/env python3
"""Dimensioned orthographic robot drawings derived from the Gazebo SDF."""
from pathlib import Path
import math
import os
import xml.etree.ElementTree as ET
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

ROOT=Path(__file__).resolve().parents[3]
SDF=Path(os.environ.get('FLIFTBOT_RENDER_SDF', ROOT/'simulation/models/flifltbot/model.sdf'))
OUT=ROOT.parent/'sizes'
SUFFIX=os.environ.get('FLIFTBOT_RENDER_SUFFIX','')
model=ET.parse(SDF).getroot().find('model')

def pose(el, path='pose'):
    n=el.find(path) if el is not None else None
    return tuple(map(float,n.text.split())) if n is not None and n.text else (0,0,0,0,0,0)

def link_pose(link):
    p=pose(link)
    ref=link.find('pose')
    parent=ref.get('relative_to') if ref is not None else None
    if parent:
        pl=model.find(f"link[@name='{parent}']")
        if pl is not None:
            pp=link_pose(pl)
            return (pp[0]+p[0],pp[1]+p[1],pp[2]+p[2],p[3],p[4],p[5])
    return p

def color_of(v):
    n=v.find('material/diffuse')
    try: return tuple(map(float,n.text.split()[:3])) if n is not None else (.42,.46,.49)
    except Exception: return (.42,.46,.49)

def getgeom(li,v):
    lp=link_pose(li); vp=pose(v)
    c=tuple(lp[i]+vp[i] for i in range(3)); s=v.find('geometry')
    b=s.find('box')
    if b is not None: return c,tuple(map(float,b.findtext('size').split())),'box',color_of(v)
    cy=s.find('cylinder')
    if cy is not None:
        r=float(cy.findtext('radius')); length=float(cy.findtext('length'))
        size=(2*r,length,2*r) if abs(abs(vp[3])-math.pi/2)<.02 else (2*r,2*r,length)
        return c,size,'cyl',color_of(v)
    sp=s.find('sphere')
    if sp is not None:
        r=float(sp.findtext('radius')); return c,(2*r,2*r,2*r),'sphere',color_of(v)
    return None

def getcode(v):
    n,l=v['name'],v['link']
    maps={'body_visual':'C1','body_top_hood':'C2','body_tiller_housing':'C3','front_board_visual':'B1',
          'bogie_cross':'A1','cheek_left_inner':'A2','cheek_left_outer':'A3','cheek_right_inner':'A4','cheek_right_outer':'A5',
          'rail_left':'A6L','rail_right':'A6R','rail_heel':'A7','post_left_visual':'P-L','post_right_visual':'P-R',
          'arm_left_visual':'A-L','arm_right_visual':'A-R','crossbar_visual':'X1','crossbar_front_visual':'X2',
          'dephan_horizontal_support':'H1','dephan_diagonal_brace':'D1','carriage_visual':'FC','drive_wheel_visual':'W2',
          'dephan_mast_m1_visual':'M1','dephan_mast_m2_visual':'M2','dephan_pr_crossbar':'XR'}
    if n in maps:return maps[n]
    if l=='base_link' and n.startswith('side_'):return 'B2L' if 'left' in n else 'B2R'
    if n.startswith('fork_wheel_'):return 'W1-'+n[-2:].upper()
    if l in ('fork_left','fork_right'):
        side='L' if l.endswith('left') else 'R'; return {'fork_visual':'F'+side,'nose':'N'+side,'slot_inner':'S'+side+'1','slot_outer':'S'+side+'2','point':'T'+side}.get(n,'F'+side)
    if n.startswith('box3_'):return 'K-'+n[5:]
    if n.startswith('frame3_'):return 'R-'+n[7:]
    if n.startswith('cam_'):return 'CAM-'+n.replace('_visual','').replace('cam_','')
    if n.startswith('tiller_'):return 'T-'+n.replace('tiller_','')
    if l=='drive_wheel_link':return 'W2'
    if l.startswith('side_') and l.endswith('_link'):return 'W3L' if 'left' in l else 'W3R'
    if n.startswith('lidar_'):
        side='L' if 'left' in n else ('R' if 'right' in n else 'D')
        return 'LD-'+side+('-mount' if 'stand' in n else '')
    if n.startswith('lidar_top'):return 'LD-T'+('-mount' if 'stand' in n else '')
    return n[:14]

V=[]
for li in model.findall('link'):
    for vis in li.findall('visual'):
        g=getgeom(li,vis)
        if g:
            c,s,k,col=g; V.append(dict(link=li.get('name'),name=vis.get('name'),center=c,size=s,kind=k,color=col))
for v in V:v['code']=getcode(v)

def fmt(v):
    if v['name']=='dephan_diagonal_brace':return 'L86 × 2 × 4 (Oy × поперёк)'
    if v['kind']=='cyl':return f"Ø{v['size'][0]*100:.1f} × L{max(v['size'])*100:.1f}"
    if v['kind']=='sphere':return f"Ø{v['size'][0]*100:.1f}"
    return ' × '.join(f'{x*100:.1f}' for x in v['size'])

def dim(ax,p0,p1,label,off=(0,0),fs=7,color='#bf2f22'):
    x0,y0=p0;x1,y1=p1;dx,dy=off;a=(x0+dx,y0+dy);b=(x1+dx,y1+dy)
    ax.annotate('',xy=b,xytext=a,arrowprops=dict(arrowstyle='<->',color=color,lw=.9,shrinkA=0,shrinkB=0))
    ax.plot([x0,a[0]],[y0,a[1]],color=color,lw=.45);ax.plot([x1,b[0]],[y1,b[1]],color=color,lw=.45)
    ax.text((a[0]+b[0])/2,(a[1]+b[1])/2,label,fontsize=fs,color=color,ha='center',va='bottom',bbox=dict(facecolor='white',edgecolor='none',alpha=.88,pad=.8),zorder=20)

def view(ax,axes,title,xlim,ylim,subset=None,codes=True,arrows=False):
    ia,ib=axes;ax.set_facecolor('white');ax.grid(True,color='#dce3e8',lw=.55);ax.set_aspect('equal',adjustable='box')
    ax.set_xlim(*xlim);ax.set_ylim(*ylim);ax.set_title(title,fontsize=13,fontweight='bold');ax.set_xlabel('XYZ'[ia]+' (м)');ax.set_ylabel('XYZ'[ib]+' (м)')
    for v in V:
        if subset is not None and v['code'] not in subset:continue
        c=v['center'];s=v['size'];x=c[ia]-s[ia]/2;y=c[ib]-s[ib]/2;w=s[ia];h=s[ib]
        if v['code']=='W2' or v['code'].startswith(('W1-','W3')):
            # Both wheel types have their cylinder axis along Y: show a round
            # face in XZ and the real rectangular side projection in XY/YZ.
            # W2 inherits the same material as the small rear W1 wheels.
            wheel_color=v['color']
            if (ia,ib)==(0,2):
                ax.add_patch(Circle((c[ia],c[ib]),s[0]/2,facecolor=wheel_color,
                                    edgecolor='#15191c',lw=1.2,zorder=7))
            else:
                ax.add_patch(Rectangle((x,y),w,h,facecolor=wheel_color,
                                       edgecolor='#15191c',lw=1.0,zorder=7))
        elif v['code']=='D1' or (v['kind']=='cyl' and max(s)>.12):
            # Project the cylinder centerline using its SDF orientation; this
            # keeps diagonal braces and the tilted tiller stem as actual rods.
            li=model.find(f"link[@name='{v['link']}']")
            node=li.find(f"visual[@name='{v['name']}']")
            q=pose(node)
            length_node=node.findtext('geometry/cylinder/length')
            if length_node is None:
                # Rectangular D1 is aligned along local Z; its long box axis
                # follows the brace centerline just as the former cylinder did.
                length=max(map(float,node.findtext('geometry/box/size').split()))
            else:
                length=float(length_node)
            axis=(math.sin(q[4])*math.cos(q[5]),math.sin(q[4])*math.sin(q[5]),math.cos(q[4]))
            # link pose (including direct relative_to translation) is already in v center.
            p=c
            p0=tuple(p[i]-axis[i]*length/2 for i in range(3));p1=tuple(p[i]+axis[i]*length/2 for i in range(3))
            ax.plot([p0[ia],p1[ia]],[p0[ib],p1[ib]],color=v['color'],lw=3,zorder=4,solid_capstyle='round')
        elif v['kind']=='box':ax.add_patch(Rectangle((x,y),w,h,facecolor=v['color'],edgecolor='#263238',lw=.7,alpha=.88,zorder=3))
        else:ax.add_patch(Circle((c[ia],c[ib]),max(w,h)/2,facecolor=v['color'],edgecolor='#263238',lw=.6,zorder=3))
        if codes and w>.025 and h>.025:ax.text(c[ia],c[ib],v['code'],ha='center',va='center',fontsize=7 if v['code']=='W2' else 5.8,color='white',weight='bold',zorder=8,bbox=dict(facecolor='#17212b' if v['code']!='W2' else '#9e1b1b',edgecolor='white',lw=.35,alpha=.9,pad=.7))
        if arrows and v['kind']=='box' and w>.035 and h>.035:
            if w>.055:dim(ax,(x,y),(x+w,y),f'{w*100:.1f}',(0,-.014),fs=5.7)
            if h>.055:dim(ax,(x+w,y),(x+w,y+h),f'{h*100:.1f}',(.013,0),fs=5.7)

# If the selected runtime SDF has no top-lidar link, create a clean preview of
# exactly that assembled robot and leave the normal all-dimensions sheets alone.
if model.find("link[@name='lidar_top']") is None:
    OUT.mkdir(exist_ok=True)
    preview=plt.figure(figsize=(22,10),facecolor='#f7f9fb')
    preview.suptitle('РОБОТ — БЕЗ ВЕРХНЕГО ЛИДАРА',fontsize=22,fontweight='bold',y=.97)
    ax1=preview.add_axes([.035,.12,.30,.78]);view(ax1,(0,1),'XY — сверху',(-.65,1.92),(-.62,.62),codes=False)
    ax2=preview.add_axes([.355,.12,.30,.78]);view(ax2,(0,2),'XZ — сбоку',(-.65,1.92),(-.18,1.85),codes=False)
    ax3=preview.add_axes([.675,.12,.29,.78]);view(ax3,(1,2),'YZ — спереди',(-.62,.62),(-.18,1.85),codes=False)
    preview.text(.5,.04,'W2 — ведущее/рулевое колесо: R = 11.5 см; центр X = 141 см от оси вращения',
                 ha='center',fontsize=12,color='#263238')
    preview.savefig(OUT/f'robot_without_upper_lidar{SUFFIX}.png',dpi=180,facecolor=preview.get_facecolor())
    print(OUT/f'robot_without_upper_lidar{SUFFIX}.png')
    raise SystemExit(0)

OUT.mkdir(exist_ok=True)
# Main sheet: dimensions and extension lines are drawn directly over the robot views.
f=plt.figure(figsize=(24,17),facecolor='#f7f9fb')
f.suptitle('РОБОТ GAZEBO — РАЗМЕРЫ НА ВИДАХ МОДЕЛИ',fontsize=23,fontweight='bold',y=.985)
f.text(.5,.961,'Габариты деталей из SDF в сантиметрах • коды на видах связаны с листом полного перечня',ha='center',fontsize=11,color='#48545e')
a=f.add_axes([.04,.54,.56,.38]);view(a,(0,1),'XY — сверху',(-.68,1.93),(-.67,.67))
b=f.add_axes([.04,.105,.56,.37]);view(b,(0,2),'XZ — сбоку',(-.68,1.94),(-.50,2.25))
c=f.add_axes([.64,.54,.32,.38]);view(c,(1,2),'YZ — спереди',(-.57,.57),(-.18,2.25))
# Overall arrow dimensions plus direct dimensions for the larger members.
dim(a,(-.185,-.55),(1.80,-.55),'198.5 см • весь X',fs=9)
dim(a,(1.82,-.45),(1.82,.45),'90 см • бампер',fs=7)
dim(a,(1.30,.37),(1.30,-.37),'73 см • корпус',(-.07,0),fs=7)
dim(a,(.99,.43),(1.03,.43),'81 см • X1',(.0,.05),fs=6)
dim(a,(1.13,.43),(1.17,.43),'81 см • X2',(.0,.11),fs=6)
dim(a,(1.01,-.405),(1.31,-.405),'30 см • A',(.0,-.04),fs=6)
dim(a,(1.335,-.375),(1.335,.375),'75 см • D1 по Y',(.09,0),fs=6)
dim(b,(-.185,0),(1.80,0),'198.5 см • кончик вилы → бампер',(.0,-.11),fs=8)
dim(b,(.98,.0),(1.62,.0),'64 см • корпус',(.0,-.06),fs=6)
dim(b,(1.31,.315),(1.31,1.015),'70 см • стойка P',(.045,0),fs=6)
dim(b,(1.335,1.115),(1.335,1.536),'42.1 см • подъём D1',(.07,0),fs=6)
dim(b,(1.95,.025),(1.95,.825),'80 см • высота корпуса',fs=6)
dim(b,(1.82,0),(1.82,2.014),'201.4 см • пол → верх палки',fs=7)
# W2 is the physical steer/drive wheel from the legacy loader model.
# Its centre is 1.410 m from the rotation axis and its measured SDF radius is 11.5 cm.
dim(b,(0,.115),(1.41,.115),'141 см • ось вращения → центр W2',(.0,-.43),fs=6)
dim(b,(1.41,.115),(1.41,.230),'R 11.5 см • W2',(.09,0),fs=6)
dim(c,(-.45,-.10),(.45,-.10),'90 см • бампер',fs=7)
dim(c,(-.365,.90),(.365,.90),'73 см • корпус',fs=7)
dim(c,(-.385,1.57),(.385,1.57),'77 см • верхняя рама',fs=6)
dim(c,(.49,.954),(.49,2.104),'115 см • M1',fs=6)
keyax=f.add_axes([.64,.105,.34,.37]);keyax.axis('off');keyax.text(0,1,'КРУПНЫЕ ДЕТАЛИ: X × Y × Z, см',fontsize=12,fontweight='bold',va='top')
key=['C1 корпус 64×73×70; C2 крышка 64×73×10; C3 кожух 14×73×54',
'B1 передний бампер 18×90×7.5; B2L/R по 64×8.5×7.5',
'FL/FR вилы по 80×17×6; просвет между вилами 20',
'P-L/R стойки 4×2×70; зазор корпус→стойка 33.5; A-L/R опоры 31×2×4; X1/X2 перекладины 4×81×4',
'K короб камеры габаритом 19×71×15; мелкие элементы K-* см. увеличенный лист',
'R рамка: R-up 4×2×48; R-top 4×75×2, нижняя перекладина 4×75×4',
'M1 4×2×106; M2 справа, зазор 4 вдоль X, высота 159.9; D1 L86, Oy 2 × поперёк 4; палки до 201.4 от пола; XR к P-R 4×2',
'W1 задние цилиндры R4×8; W2 такой же цвет, R11.5×8 (Ø23), центр X=141; W3 боковые Ø10×9 см',
'На деталях нанесены коды. Полный размер каждого элемента и центра координат — в перечне.']
for i,t in enumerate(key):keyax.text(.01,.89-i*.097,t,fontsize=8.1,va='top',wrap=True)
f.text(.04,.025,'Ось задних колёс — начало координат; +X к корпусу, +Y влево. Размеры, оценённые по фото, отмечены отдельно.',fontsize=10,color='#48545e')
f.savefig(OUT/f'robot_all_dimensions{SUFFIX}.png',dpi=190,facecolor=f.get_facecolor())

# Upper assembly close-up, codes printed on each part and dimension arrows on the visible cross section.
upper= [v for v in V if v['name'].startswith(('post_','arm_','crossbar','box3_','frame3_','dephan_','tiller_','cam_')) or v['name']=='body_top_hood']
f2=plt.figure(figsize=(24,16),facecolor='#f7f9fb');f2.suptitle('ВЕРХНИЙ УЗЕЛ — РАЗМЕРНЫЕ ЛИНИИ И ПОЛНЫЕ ГАБАРИТЫ ДЕТАЛЕЙ',fontsize=20,fontweight='bold',y=.985)
ax=f2.add_axes([.035,.12,.29,.80]);view(ax,(1,2),'YZ — вид спереди',(-.55,.55),(.72,2.20),{v['code'] for v in upper},True,False)
dim(ax,(-.375,1.115),(.375,1.536),'86 см • D1, 2 × 4',(-.045,.015),fs=7)
ax_xz=f2.add_axes([.35,.12,.27,.80]);view(ax_xz,(0,2),'XZ — сбоку: M1, M2 вдоль X',(.98,1.72),(.72,2.20),{v['code'] for v in upper},True,True)
dim(ax_xz,(1.335,2.014),(1.415,2.014),'8 см по центрам',(.0,.045),fs=6)
dim(ax_xz,(1.355,1.97),(1.395,1.97),'4 см чистый зазор',(.0,-.025),fs=6)
dim(ax_xz,(1.49,.954),(1.49,2.014),'106 см • M1',fs=5.5)
dim(ax_xz,(1.60,.415),(1.60,2.014),'159.9 см • M2',fs=5.5)
leg=f2.add_axes([.65,.10,.34,.82]);leg.axis('off');leg.text(0,1,'КОД — X × Y × Z, см; центр X,Y,Z, см',fontsize=12,fontweight='bold',va='top')
for i,v in enumerate(upper):
 p=v['center'];leg.text(0,.96-i*.0245,f"{v['code']:<12} {fmt(v):<22} @ {p[0]*100:.1f},{p[1]*100:.1f},{p[2]*100:.1f}",fontsize=7.2,va='top',family='monospace')
f2.text(.04,.045,'W2 вне верхнего узла: R=11.5 см; центр X=141 см от оси вращения. Размеры примитивов считаны из SDF.',fontsize=10,color='#48545e')
wheel_ax=f2.add_axes([.88,.005,.10,.09]);wheel_ax.set_aspect('equal');wheel_ax.axis('off')
wheel_ax.add_patch(Circle((.32,.48),.29,facecolor='#d62828',edgecolor='#15191c',lw=1.5))
wheel_ax.text(.68,.65,'W2',fontsize=10,fontweight='bold',color='#b71c1c',ha='left')
wheel_ax.text(.68,.32,'R 11.5 см',fontsize=8,color='#263238',ha='left')
wheel_ax.annotate('',(.32,.77),(.32,.48),arrowprops={'arrowstyle':'<->','color':'#b71c1c','lw':1.2})
f2.savefig(OUT/f'robot_upper_detail_dimensions{SUFFIX}.png',dpi=190,facecolor=f2.get_facecolor())

# Complete visual component inventory to make small and overlapping details measurable too.
f3=plt.figure(figsize=(19,22),facecolor='white');f3.suptitle('ПОЛНЫЙ ПЕРЕЧЕНЬ ГЕОМЕТРИИ: КОДЫ, ГАБАРИТЫ И КООРДИНАТЫ ИЗ SDF',fontsize=20,fontweight='bold',y=.985)
tabax=f3.add_axes([.035,.035,.93,.925]);tabax.axis('off');rows=[]
for v in sorted(V,key=lambda q:(q['code'],q['link'],q['name'])):
 p=v['center'];rows.append([v['code'],v['link']+'/'+v['name'],fmt(v),f'{p[0]*100:.1f}, {p[1]*100:.1f}, {p[2]*100:.1f}'])
t=tabax.table(cellText=rows,colLabels=['Код на видах','Звено / имя детали','Габарит X×Y×Z, см','Центр X,Y,Z, см'],colWidths=[.13,.42,.20,.25],loc='upper left',cellLoc='left',bbox=[0,0,1,1]);t.auto_set_font_size(False);t.set_fontsize(7.3)
for (r,col),cell in t.get_celld().items():
 cell.set_edgecolor('#cbd3d9');cell.set_linewidth(.45);cell.set_facecolor('#263640' if r==0 else ('#eff3f5' if r%2==0 else 'white'))
 if r>0 and rows[r-1][0]=='W2':cell.set_facecolor('#fde2e2')
 if r==0:cell.get_text().set_color('white');cell.get_text().set_weight('bold')
 if r>0 and rows[r-1][0]=='W2' and col==0:cell.get_text().set_color('#b71c1c');cell.get_text().set_weight('bold')
f3.text(.04,.012,'W2 ведущее/рулевое колесо: R=11.5 см; центр по Ox=141 см от оси вращения.',fontsize=10,color='#263238')
f3.savefig(OUT/f'robot_all_parts_dimension_legend{SUFFIX}.png',dpi=190,facecolor='white')

# Roof plan close-up: show the complete camera opening and camera footprint.
roof_names={'box3_top_xneg_front_lip','box3_top_xneg_rear','box3_top_xneg_inner',
            'box3_top_xpos','box3_top_camera_hole_rear','box3_top_camera_hole_outer',
            'box3_top_yneg'}
roof=[v for v in V if v['name'] in roof_names]
f4=plt.figure(figsize=(10,8),facecolor='#f7f9fb')
f4.suptitle('КАМЕРА, СМОТРЯЩАЯ ВВЕРХ — ОТВЕРСТИЕ В КРЫШКЕ',fontsize=17,fontweight='bold',y=.96)
roofax=f4.add_axes([.10,.12,.80,.75]);roofax.set_aspect('equal');roofax.set_facecolor('white');roofax.grid(True,color='#dce3e8',lw=.6)
roofax.set_xlim(1.00,1.25);roofax.set_ylim(-.38,.48);roofax.set_xlabel('X (м)');roofax.set_ylabel('Y (м)')
for v in roof:
    c=v['center'];s=v['size'];roofax.add_patch(Rectangle((c[0]-s[0]/2,c[1]-s[1]/2),s[0],s[1],
        facecolor=v['color'],edgecolor='#17212b',lw=1.1,alpha=.92))
hole_x0,hole_x1=1.125,1.205;hole_y0,hole_y1=-.314,-.234
roofax.add_patch(Rectangle((hole_x0,hole_y0),hole_x1-hole_x0,hole_y1-hole_y0,
    fill=False,edgecolor='#c62828',lw=2,linestyle='--',zorder=9))
roofax.add_patch(Rectangle((1.127-.055/2,-.274-.055/2),.055,.055,
    facecolor='#58a6d6',edgecolor='#145477',alpha=.8,lw=1.4,zorder=10))
roofax.plot(1.127,-.274,'o',color='#ef6c00',ms=5,zorder=11)
roofax.text(1.082,-.278,'CAM-up',fontsize=9,color='#103f5c',weight='bold',zorder=12)
dim(roofax,(hole_x0,hole_y0),(hole_x1,hole_y0),'8 см',(.0,-.013),fs=9)
dim(roofax,(hole_x1,hole_y0),(hole_x1,hole_y1),'8 см',(.012,0),fs=9)
roofax.text(1.005,.435,'Синее — камера 5.5×5.5 см; красная рамка — квадратное отверстие 8×8 см.',fontsize=9,
            bbox=dict(facecolor='white',edgecolor='none',alpha=.9,pad=2))
f4.savefig(OUT/f'camera_up_aperture{SUFFIX}.png',dpi=180,facecolor=f4.get_facecolor())
print(OUT/f'robot_all_dimensions{SUFFIX}.png');print(OUT/f'robot_upper_detail_dimensions{SUFFIX}.png');print(OUT/f'robot_all_parts_dimension_legend{SUFFIX}.png');print(OUT/f'camera_up_aperture{SUFFIX}.png')
