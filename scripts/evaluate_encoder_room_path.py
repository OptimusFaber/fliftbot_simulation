#!/usr/bin/env python3
"""Integrate a real encoder track in tag-98 coordinates and check room clearance."""
import argparse, json, math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WHEELBASE = 1.410
# Conservative ground footprint around the rear-axle / model origin.
X_MIN, X_MAX, HALF_Y = -0.185, 1.745, 0.45


def corners(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+c*lx-s*ly, y+s*lx+c*ly)
            for lx, ly in ((X_MIN,-HALF_Y),(X_MAX,-HALF_Y),
                           (X_MAX,HALF_Y),(X_MIN,HALF_Y))]


def projections(poly, axis):
    vals = [p[0]*axis[0]+p[1]*axis[1] for p in poly]
    return min(vals), max(vals)


def overlap(a, b):
    for poly in (a, b):
        for p, q in zip(poly, poly[1:]+poly[:1]):
            axis = (-(q[1]-p[1]), q[0]-p[0])
            aa, ab = projections(a, axis); ba, bb = projections(b, axis)
            if ab < ba or bb < aa: return False
    return True


def rect_poly(r):
    x, y, w, d = (float(r[k]) for k in ("x","y","w","d"))
    return [(x,y),(x+w,y),(x+w,y+d),(x,y+d)]


def inside_room(poly, room_x, room_y, cut_w, cut_h):
    return all(0 <= x <= room_x and 0 <= y <= room_y
               and not (x < cut_w and y < cut_h) for x, y in poly)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--encoder", required=True); ap.add_argument("--floorplan", required=True)
    ap.add_argument("--out", required=True); ap.add_argument("--plot", required=True)
    ap.add_argument("--start-x", type=float, required=True); ap.add_argument("--start-y", type=float, required=True)
    ap.add_argument("--start-yaw-deg", type=float, required=True)
    args = ap.parse_args()
    samples = [json.loads(s) for s in Path(args.encoder).read_text().splitlines() if s.strip()]
    samples.sort(key=lambda q: float(q["enc_unix"]))
    # Integrate in the tag-98 frame: +X south, +Y east.
    x, y, yaw = args.start_x, args.start_y, math.radians(args.start_yaw_deg)
    local = []
    for i, q in enumerate(samples):
        local.append((x, y, yaw, float(q["enc_unix"])))
        if i + 1 == len(samples): break
        n = samples[i+1]; dt = max(0.0, min(float(n["enc_unix"])-float(q["enc_unix"]), .5))
        v = -.5*(float(q["enc_v"])+float(n["enc_v"]))
        steer = math.radians(.5*(float(q["enc_dgr"])+float(n["enc_dgr"])))
        wz = v*math.sin(steer)/WHEELBASE; da = wz*dt
        if abs(wz) < 1e-10: dx, dy = v*math.cos(steer)*dt, 0.0
        else:
            radius = v*math.cos(steer)/wz
            dx, dy = radius*math.sin(da), radius*(1-math.cos(da))
        c, s = math.cos(yaw), math.sin(yaw)
        x += c*dx-s*dy; y += s*dx+c*dy; yaw = math.atan2(math.sin(yaw+da),math.cos(yaw+da))
    # tag +X -> room -Y; tag +Y -> room +X.
    route = [(11.685+y, 3.525-x, yaw-math.pi/2, t) for x,y,yaw,t in local]
    fp = json.loads(Path(args.floorplan).read_text())
    obstacles = [(f"static_{i}", rect_poly(r)) for i,r in enumerate(fp["static_rects_m"])]
    for name, r in fp["dynamic"].items():
        if name == "forklift_k1" or name in ("note", "cargo_box"): continue
        body = r.get("body", r) if isinstance(r, dict) else None
        if isinstance(body, dict) and all(k in body for k in ("x","y","w","d")):
            obstacles.append((name, rect_poly(body)))
    room_x, room_y = fp["room_size_m"]; cut_w, cut_h = fp["cutout_m"]
    collisions = []
    # 20 Hz source is much denser than needed for a continuous footprint check.
    for index in range(0, len(route), 4):
        rx, ry, ra, t = route[index]; body = corners(rx, ry, ra)
        hits = []
        if not inside_room(body, room_x, room_y, cut_w, cut_h): hits.append("room_boundary")
        hits.extend(name for name, poly in obstacles if overlap(body, poly))
        if hits: collisions.append({"index":index,"t":t,"room_pose":[rx,ry,ra],"hits":hits})
    payload = {
        "frame": "tag 98: (0,0), +X south, +Y east",
        "tag98_room_xy_m": [11.685,3.525],
        "start_tag_pose": [args.start_x,args.start_y,args.start_yaw_deg],
        "start_room_pose": [route[0][0],route[0][1],math.degrees(route[0][2])],
        "footprint_m": {"x_min":X_MIN,"x_max":X_MAX,"half_y":HALF_Y},
        "samples": len(route), "collision_samples": len(collisions),
        "collision_free": not collisions, "collisions": collisions,
    }
    out_path = Path(args.out); out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload,indent=2)+"\n")
    fig, ax = plt.subplots(figsize=(13,6)); ax.set_aspect("equal")
    ax.set_xlim(-.2,room_x+.2); ax.set_ylim(-.2,room_y+.2)
    for _,poly in obstacles:
        ax.fill([p[0] for p in poly],[p[1] for p in poly],color=".65",alpha=.7)
    ax.plot([q[0] for q in route],[q[1] for q in route],color="#1677ff",lw=1,label="integrated encoder route")
    if collisions:
        ax.scatter([route[c["index"]][0] for c in collisions],[route[c["index"]][1] for c in collisions],s=5,c="red",label="footprint collision")
    ax.scatter([route[0][0]],[route[0][1]],s=80,c="limegreen",edgecolors="black",label="start")
    ax.scatter([11.685],[3.525],marker="x",s=100,c="darkorange",label="tag 98 / (0,0)")
    ax.grid(alpha=.2); ax.legend(); ax.set_xlabel("room X, m"); ax.set_ylabel("room Y, m")
    ax.set_title(f"Encoder route clearance: {'PASS' if not collisions else 'COLLISIONS'}")
    plot_path = Path(args.plot); plot_path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout(); fig.savefig(plot_path,dpi=200); plt.close(fig)
    print(json.dumps({k:payload[k] for k in ("start_room_pose","samples","collision_samples","collision_free")},indent=2))


if __name__ == "__main__": main()
