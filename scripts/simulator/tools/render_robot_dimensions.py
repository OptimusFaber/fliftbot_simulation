#!/usr/bin/env python3
"""Draw dimensioned orthographic views from the current Gazebo SDF model."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle


ROOT = Path(__file__).resolve().parents[3]
SDF = ROOT / "simulation/models/flifltbot/model.sdf"
OUTPUT = ROOT.parent / "sizes/model_dimensions_updated.png"
model = ET.parse(SDF).getroot().find("model")


def xyz(parent, tag="pose"):
    node = parent.find(tag)
    return tuple(map(float, node.text.split()[:3])) if node is not None else (0, 0, 0)


def link(name):
    return model.find(f"link[@name='{name}']")


def visual_box(link_name, visual_name):
    parent = link(link_name)
    visual = parent.find(f"visual[@name='{visual_name}']")
    lp, vp = xyz(parent), xyz(visual)
    centre = tuple(lp[i] + vp[i] for i in range(3))
    size = tuple(map(float, visual.find("geometry/box/size").text.split()))
    return centre, size


def collision_box(link_name, collision_name):
    parent = link(link_name)
    collision = parent.find(f"collision[@name='{collision_name}']")
    lp, cp = xyz(parent), xyz(collision)
    centre = tuple(lp[i] + cp[i] for i in range(3))
    size = tuple(map(float, collision.find("geometry/box/size").text.split()))
    return centre, size


def bounds(box, a, b):
    centre, size = box
    return (
        centre[a] - size[a] / 2,
        centre[b] - size[b] / 2,
        size[a],
        size[b],
    )


def rect(ax, box, a, b, color, edge="#263238", alpha=1):
    x, y, w, h = bounds(box, a, b)
    ax.add_patch(Rectangle((x, y), w, h, facecolor=color, edgecolor=edge,
                           linewidth=1.2, alpha=alpha, zorder=2))


def dim(ax, x0, x1, y, label, color="#243746", fontsize=11):
    ax.annotate("", (x1, y), (x0, y),
                arrowprops={"arrowstyle": "<->", "color": color, "lw": 1.5})
    ax.text((x0 + x1) / 2, y + 0.025, label, ha="center", va="bottom",
            fontsize=fontsize, color=color, weight="bold")


def vdim(ax, y0, y1, x, label, color="#243746", fontsize=11):
    ax.annotate("", (x, y1), (x, y0),
                arrowprops={"arrowstyle": "<->", "color": color, "lw": 1.5})
    ax.text(x + 0.025, (y0 + y1) / 2, label, va="center", ha="left",
            rotation=90, fontsize=fontsize, color=color, weight="bold")


body = collision_box("base_link", "body_collision")
body_base = visual_box("base_link", "body_visual")
body_hood = visual_box("base_link", "body_top_hood")
body_shroud = visual_box("base_link", "body_tiller_housing")
board = visual_box("base_link", "front_board_visual")
side_l = visual_box("base_link", "side_left_visual")
side_r = visual_box("base_link", "side_right_visual")
forks = [(visual_box(f"fork_{side}", "fork_visual"),
          visual_box(f"fork_{side}", "nose"),
          visual_box(f"fork_{side}", "point")) for side in ("left", "right")]
mast1 = visual_box("lidar_top", "dephan_mast_m1_visual")
mast2 = visual_box("lidar_top", "dephan_mast_m2_visual")
carriage = visual_box("fork_carriage", "carriage_visual")
upper_frame_names = [
    "post_left_visual", "post_right_visual", "arm_left_visual",
    "arm_right_visual", "crossbar_visual", "crossbar_front_visual",
    "box3_bottom", "box3_back_bottom", "box3_back_top",
    "box3_back_left", "box3_back_right", "box3_left", "box3_right",
    "box3_front_bot", "box3_front_top", "box3_front_mid",
    "box3_top_xneg_front_lip", "box3_top_xneg_rear", "box3_top_xneg_inner",
    "box3_top_xpos", "box3_top_camera_hole_rear", "box3_top_camera_hole_outer", "box3_top_yneg",
    "frame3_bottom", "frame3_top", "frame3_up_left", "frame3_up_right",
]
upper_frame = [visual_box("base_link", name) for name in upper_frame_names]
brace_visual = link("base_link").find("visual[@name='dephan_diagonal_brace']")
brace_pose = tuple(map(float, brace_visual.findtext("pose").split()))
brace_length_node = brace_visual.findtext("geometry/cylinder/length")
if brace_length_node is None:
    brace_length = max(map(float, brace_visual.findtext("geometry/box/size").split()))
else:
    brace_length = float(brace_length_node)
brace_axis = (math.sin(brace_pose[4])*math.cos(brace_pose[5]),
              math.sin(brace_pose[4])*math.sin(brace_pose[5]),
              math.cos(brace_pose[4]))
brace_mid = (brace_pose[0], brace_pose[1], brace_pose[2] + xyz(link("base_link"))[2])
brace_a = tuple(brace_mid[i] + brace_length/2*brace_axis[i] for i in range(3))
brace_b = tuple(brace_mid[i] - brace_length/2*brace_axis[i] for i in range(3))
lower_l = xyz(link("lidar_left"))
lower_r = xyz(link("lidar_right"))
dephan = xyz(link("lidar_top"))
camera_local = xyz(link("base_link").find("sensor[@name='camera_up']"))
camera = tuple(camera_local[i] + xyz(link("base_link"))[i] for i in range(3))
body_rear = body[0][0] - body[1][0] / 2
body_front = body[0][0] + body[1][0] / 2
head_front = board[0][0] + board[1][0] / 2
fork_tip = min(box[0][0] - box[1][0] / 2 for pieces in forks for box in pieces)
body_bottom = body[0][2] - body[1][2] / 2
body_top = body[0][2] + body[1][2] / 2
color = {"body": "#c9ced3", "board": "#4f5a62", "fork": "#50585e",
         "camera": "#1976d2", "dephan": "#238a43", "lower": "#913fb1"}

fig = plt.figure(figsize=(19, 12), facecolor="#f7f9fb")
gs = fig.add_gridspec(2, 3, height_ratios=[1.3, 0.9], hspace=0.38, wspace=0.23,
                      left=0.045, right=0.965, top=0.90, bottom=0.08)
axs = [fig.add_subplot(gs[i, j]) for i in range(2) for j in range(3)]
for ax in axs:
    ax.set_facecolor("white")
    ax.grid(True, color="#dbe2e7", linewidth=0.65, zorder=0)
    ax.tick_params(labelsize=9, colors="#53606a")
    for spine in ax.spines.values():
        spine.set_color("#cad3da")

# Top plan: the fork and body dimensions are drawn from the SDF boxes.
ax = axs[0]
rect(ax, body_base, 0, 1, "#303a42")
rect(ax, body_hood, 0, 1, "#49535b", alpha=.8)
rect(ax, body_shroud, 0, 1, "#222b31", alpha=.9)
for box in (side_l, side_r, board): rect(ax, box, 0, 1, color["board"])
for pieces in forks:
    for box in pieces: rect(ax, box, 0, 1, color["fork"])
rect(ax, carriage, 0, 1, "#59636b")
for wx, wy, width, depth, wc in [(-.045,.185,.08,.08,"#b25b29"),(.045,.185,.08,.08,"#b25b29"),
                                 (-.045,-.185,.08,.08,"#b25b29"),(.045,-.185,.08,.08,"#b25b29"),
                                 (1.41,0,.23,.08,"#b25b29")]:
    ax.add_patch(Rectangle((wx-width/2,wy-depth/2),width,depth,facecolor=wc,
                           edgecolor="white",lw=1.1,zorder=4))
for wx, wy in [(1.41,.34),(1.41,-.34)]:
    ax.add_patch(Rectangle((wx-.05,wy-.045),.10,.09,facecolor="#252b30",
                           edgecolor="white",lw=1.1,zorder=4))
for box in upper_frame:
    rect(ax, box, 0, 1, "#667c88", alpha=.55)
ax.plot([brace_a[0],brace_b[0]],[brace_a[1],brace_b[1]],color="#222a30",lw=3,zorder=5)
ax.scatter([0], [0], s=60, color="#d32f2f", zorder=6)
ax.text(0.02, 0.02, "ось вращения", color="#b71c1c", fontsize=9)
for pos, c, label in [(dephan, color["dephan"], "DePHAN"),
                      (camera, color["camera"], "камера"),
                      (lower_l, color["lower"], "нижний Л"),
                      (lower_r, color["lower"], "нижний П")]:
    ax.scatter([pos[0]], [pos[1]], s=90, color=c, edgecolor="white", linewidth=1, zorder=6)
    offsets = {"DePHAN": (-36, 18), "камера": (6, -16),
               "нижний Л": (4, -18), "нижний П": (4, -18)}
    ax.annotate(label, (pos[0], pos[1]), xytext=offsets[label], textcoords="offset points",
                fontsize=9, color=c, weight="bold")
dim(ax, fork_tip, head_front, -0.73, f"{(head_front-fork_tip)*100:.1f} см  модель целиком")
dim(ax, fork_tip, body_rear, -0.63, f"{(body_rear-fork_tip)*100:.1f} см  кончик вил → корпус", fontsize=10)
dim(ax, body_rear, body_front, 0.61, "64 см  корпус")
dim(ax, 0, 1.41, -0.48, "141 см: ось вращения → центр W2")
ax.set(xlim=(-0.31, 2.03), ylim=(-0.84, 0.76), xlabel="X, м → голова", ylabel="Y, м → влево",
       title="План XY — вид сверху")
ax.set_aspect("equal", adjustable="box")

# Side XZ view.
ax = axs[1]
rect(ax, body_base, 0, 2, "#303a42")
hood_x, hood_z, hood_w, hood_h = bounds(body_hood, 0, 2)
hood_pitch = float(link("base_link").find("visual[@name='body_top_hood']/pose").text.split()[4])
hood_cx, hood_cz = body_hood[0][0], body_hood[0][2]
hood_vertices = []
for lx,lz in [(-hood_w/2,-hood_h/2),(hood_w/2,-hood_h/2),
              (hood_w/2,hood_h/2),(-hood_w/2,hood_h/2)]:
    hood_vertices.append((hood_cx + math.cos(hood_pitch)*lx + math.sin(hood_pitch)*lz,
                          hood_cz - math.sin(hood_pitch)*lx + math.cos(hood_pitch)*lz))
ax.add_patch(Polygon(hood_vertices,closed=True,facecolor="#49535b",edgecolor="#263238",lw=1.2,zorder=3))
rect(ax, body_shroud, 0, 2, "#222b31")
rect(ax, board, 0, 2, color["board"])
for pieces in forks:
    for box in pieces: rect(ax, box, 0, 2, color["fork"], alpha=.75)
rect(ax, carriage, 0, 2, "#59636b")
for wx,wz,r,wc in [(-.045,.04,.04,"#b25b29"),(.045,.04,.04,"#b25b29"),(1.41,.115,.115,"#b25b29"),
                   (1.41,.05,.05,"#252b30")]:
    ax.add_patch(Circle((wx,wz),r,facecolor=wc,edgecolor="white",lw=1.4,zorder=4))
for box in upper_frame:
    rect(ax, box, 0, 2, "#667c88", alpha=.68)
ax.plot([brace_a[0],brace_b[0]],[brace_a[2],brace_b[2]],color="#222a30",lw=4,zorder=5)
for mast in (mast1,mast2): rect(ax, mast, 0, 2, "#30383e")
ax.scatter([camera[0], dephan[0], lower_l[0]], [camera[2], dephan[2], lower_l[2]],
           c=[color["camera"], color["dephan"], color["lower"]], s=[110,120,95],
           edgecolor="white", zorder=6)
ax.text(camera[0]-.52,camera[2]+.05,"камера 124.8 см",color=color["camera"],fontsize=10,weight="bold")
ax.text(dephan[0]-.6,dephan[2]+.05,"DePHAN 210.4 см",color=color["dephan"],fontsize=10,weight="bold")
ax.text(lower_l[0]-.56,lower_l[2]+.09,"нижние 11.7 см",color=color["lower"],fontsize=10,weight="bold")
vdim(ax, body_bottom, body_top, 1.95, "80 см корпус")
dim(ax, 0, body_rear, -.17, "98 см  ось → корпус", fontsize=10)
dim(ax, 0, 1.41, -.43, "141 см: ось вращения → центр W2", fontsize=8)
vdim(ax, .115, .230, 1.52, "R=11.5 см", fontsize=7)
ax.axhline(0,color="#737f88",lw=1.3)
ax.set(xlim=(-.31,2.18),ylim=(-.52,2.39),xlabel="X, м → голова",ylabel="Z, м ↑",
       title="Бок XZ — высоты датчиков")
ax.set_aspect("equal", adjustable="box")

# Head-on YZ view.
ax = axs[2]
rect(ax, body_base, 1, 2, "#303a42")
rect(ax, body_hood, 1, 2, "#49535b")
rect(ax, body_shroud, 1, 2, "#222b31", alpha=.65)
rect(ax, board, 1, 2, color["board"])
for pieces in forks:
    for box in pieces: rect(ax, box, 1, 2, color["fork"], alpha=.65)
rect(ax, carriage, 1, 2, "#59636b")
for wy,wz,w,h in [(.185,.04,.08,.08),(-.185,.04,.08,.08),(0,.115,.08,.23)]:
    ax.add_patch(Rectangle((wy-w/2,wz-h/2),w,h,facecolor="#b25b29",
                           edgecolor="white",lw=1.1,zorder=4))
for wy,wz in [(.34,.05),(-.34,.05)]:
    ax.add_patch(Rectangle((wy-.045,wz-.05),.09,.10,facecolor="#252b30",
                           edgecolor="white",lw=1.1,zorder=4))
for box in upper_frame:
    rect(ax, box, 1, 2, "#667c88", alpha=.68)
ax.plot([brace_a[1],brace_b[1]],[brace_a[2],brace_b[2]],color="#222a30",lw=4,zorder=5)
for mast in (mast1,mast2): rect(ax, mast, 1, 2, "#30383e")
for pos,c in [(lower_l,color["lower"]),(lower_r,color["lower"]),
              (camera,color["camera"]),(dephan,color["dephan"])]:
    ax.scatter([pos[1]], [pos[2]], s=100, color=c, edgecolor="white", zorder=6)
ax.text(.40,.43,"W2  R=11.5 см",ha="left",fontsize=8,color="#252b30",weight="bold",
        bbox={"facecolor":"white","edgecolor":"#252b30","alpha":.9,"pad":2},zorder=7)
dim(ax, -.365,.365, .98, "73 см корпус", fontsize=10)
dim(ax, lower_r[1], lower_l[1], .18, "74 см между лидарами", color=color["lower"], fontsize=10)
dim(ax, -.45,.45, -.18, "90 см полный габарит", fontsize=10)
ax.axhline(0,color="#737f88",lw=1.3)
ax.set(xlim=(-.64,.68),ylim=(-.28,2.39),xlabel="Y, м → влево",ylabel="Z, м ↑",
       title="Фасад YZ — ширина и стойка")
ax.set_aspect("equal", adjustable="box")

# Lower panels make the coordinate system and sensor offsets explicit.
ax = axs[3]
ax.axis("off")
ax.text(0,.98,"Координаты от оси вращения",fontsize=14,weight="bold",va="top",transform=ax.transAxes)
rows=[("DePHAN, вилы опущены",dephan,color["dephan"]),
      ("Камера",camera,color["camera"]),
      ("Нижний левый",lower_l,color["lower"]),
      ("Нижний правый",lower_r,color["lower"])]
for i,(name,p,c) in enumerate(rows):
    y=.80-i*.19
    ax.text(.02,y,name,fontsize=12,color=c,weight="bold",transform=ax.transAxes)
    ax.text(.98,y,f"X {p[0]*100:.1f}   Y {p[1]*100:+.1f}   Z {p[2]*100:.1f} см",
            fontsize=11,ha="right",transform=ax.transAxes)

ax = axs[4]
ax.axis("off")
ax.text(0,.98,"Основные размеры модели",fontsize=14,weight="bold",va="top",transform=ax.transAxes)
rows=[("Вилы: ширина / просвет", "17 / 20 см"),
      ("Корпус: длина × ширина × высота", "64 × 73 × 80 см"),
      ("Ось → корпус, вилы вниз", f"{body_rear*100:.0f} см"),
      ("Ось → корпус, вилы вверх", "91 см (замер)"),
      ("Ведущее/рулевое колесо W2", "R 11.5 см; центр X 141 см")]
for i,(name,value) in enumerate(rows):
    y=.80-i*.19
    ax.text(.02,y,name,fontsize=11,transform=ax.transAxes)
    ax.text(.98,y,value,fontsize=11,ha="right",weight="bold",transform=ax.transAxes)

ax = axs[5]
ax.axis("off")
ax.text(0,.98,"Как читать схему",fontsize=14,weight="bold",va="top",transform=ax.transAxes)
ax.text(.02,.80,"●  красный — ось вращения (0, 0, 0)",color="#b71c1c",fontsize=11,transform=ax.transAxes)
ax.text(.02,.62,"●  зелёный — верхний DePHAN",color=color["dephan"],fontsize=11,transform=ax.transAxes)
ax.text(.02,.44,"●  синий — камера",color=color["camera"],fontsize=11,transform=ax.transAxes)
ax.text(.02,.26,"●  фиолетовый — нижние лидары",color=color["lower"],fontsize=11,transform=ax.transAxes)
ax.text(.02,.08,"Контуры — упрощённая визуальная геометрия Gazebo SDF.",fontsize=10,
        color="#54616a",transform=ax.transAxes)

fig.suptitle("Робот для Gazebo — виды и размеры",fontsize=21,fontweight="bold")
fig.text(.5,.035,"Модель с опущенными вилами • размеры в сантиметрах • размеры STEP в эту схему не перенесены",
         ha="center",fontsize=11,color="#53616a")
OUTPUT.parent.mkdir(exist_ok=True)
fig.savefig(OUTPUT,dpi=150,facecolor=fig.get_facecolor())
print(OUTPUT)

# A separate fabrication-style index keeps every requested part legible.
parts = [
 ('B1','Передний бампер','18 × 90 × 7.5','X 162–180; Y ±45; Z 2.5–10','SDF'),
 ('B2','Боковые бамперы (2)','64 × 8.5 × 7.5','X 98–162; Y ±40.75','SDF'),
 ('C1','Корпус, габарит','64 × 73 × 80','X 98–162; Y ±36.5; Z 2.5–82.5','SDF'),
 ('C2','Нижняя секция корпуса','64 × 73 × 70','форма и размер из SDF','SDF'),
 ('C3','Наклонная крышка','64 × 73 × 10','наклон 4.58°','SDF'),
 ('C4','Задний кожух','14 × 73 × 54','поверх корпуса','SDF'),
 ('F1','Вилы (2), прямой участок','80 × 17 × 6','просвет между вилами 20','SDF'),
 ('U1','Нижние стойки (2)','4 × 2 × 70','X 133.5; Y ±37.5','SDF'),
 ('U2','Продольные опоры (2)','30 × 4 × 4','X 116; Y ±38.5','SDF'),
 ('U3','Поперечины под коробом (2)','4 × 81 × 4','X 101 и 115; Z 109.5','SDF'),
 ('K1','Короб камеры, габарит','19 × 71 × 15','X 108.5; низ Z 111.5','SDF'),
 ('R1','Верхняя рамка: стойки (2)','4 × 2 × 48','X 101.5; Y ±35.5','SDF'),
 ('R2','Верхняя рамка: поперечины','нижняя 4 × 75 × 4; R-top 4 × 75 × 2','X 101.5; Z 118.5, 157.5','SDF'),
 ('M1','Палка DePHAN, левая','4 × 2 × 106','X 133.5; Y +37.5; Z 95.4–201.4','SDF'),
 ('M2','Палка DePHAN, правая','4 × 2 × 159.9','X 141.5; Y +37.5; Z 41.5–201.4','SDF'),
 ('D1','Наклонная прямоугольная балка','L 86; сечение Oy 4 × Oz 2','X 133.5; Y −37.5→+37.5; Z 111.5→153.6','SDF'),
 ('W1','Задние колёса, цилиндры (2)','R 4; Ø 8 × ширина 8','X 0; Y ±18.5; центр Z 4','SDF'),
 ('W2','Ведущее/рулевое колесо','R 11.5; Ø 23 × ширина 8','ось вращения → центр по Ox 141; Y 0; центр Z 11.5','старая модель loader'),
 ('W3','Боковые ролики (2)','Ø 10 × 9','X 141; Y ±34; центр Z 5','SDF'),
]
fig2 = plt.figure(figsize=(20, 14), facecolor='white')
fig2.suptitle('Детали робота Gazebo — размеры и расположение', fontsize=23, fontweight='bold', y=.975)
fig2.text(.04,.935,'Все линейные размеры в см. Координаты — от оси вращения, вилы опущены.',fontsize=12,color='#46535d')
a = fig2.add_axes([.04,.27,.92,.64]); a.axis('off')
headers=['Код','Деталь','Размер (X × Y × Z)','Положение / примечание','Источник']
widths=[.06,.26,.20,.37,.11]
table=a.table(cellText=parts,colLabels=headers,colWidths=widths,loc='upper left',cellLoc='left',colLoc='left',bbox=[0,0,1,1])
table.auto_set_font_size(False); table.set_fontsize(10.5)
for (row,col),cell in table.get_celld().items():
    cell.set_edgecolor('#cbd3d9');cell.set_linewidth(.65)
    cell.set_facecolor('#263640' if row==0 else ('#eef3f6' if row%2==0 else 'white'))
    if row>0 and parts[row-1][0]=='W2': cell.set_facecolor('#fde2e2')
    if row==0: cell.get_text().set_color('white');cell.get_text().set_weight('bold')
    if row>0 and col==0: cell.get_text().set_weight('bold')
    if row>0 and parts[row-1][0]=='W2' and col==0: cell.get_text().set_color('#b71c1c')
    if row>0 and col==4 and parts[row-1][4]=='по фото': cell.get_text().set_color('#a5570b')
fig2.text(.04,.225,'Датчики — ваши замеры',fontsize=14,fontweight='bold')
fig2.text(.04,.185,'DePHAN  X 137.6  Y +30.1  Z 210.4     |     Камера  X 107.7  Y −27.4  Z 124.8',fontsize=12)
fig2.text(.04,.150,'Нижние лидары  X 163  Y ±37  Z 11.7; расстояние между ними по Y 74',fontsize=12)
fig2.text(.04,.105,'Проверочные длины модели: ось → корпус 98; кончик вил → корпус 116.5; весь X 198.5.',fontsize=12)
fig2.text(.04,.070,'При поднятых вилах ось → корпус 91 (ваш замер). Позиция DePHAN в этом положении не замерена.',fontsize=11,color='#53616a')
fig2.text(.04,.035,'Размеры геометрии взяты из текущего SDF; STEP не даёт автоматического соответствия деталям SDF.',fontsize=10.5,color='#a5570b')
output2=OUTPUT.parent/'model_parts_dimensions.png'
fig2.savefig(output2,dpi=150,facecolor='white')
print(output2)
