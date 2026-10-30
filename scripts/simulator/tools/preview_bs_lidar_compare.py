#!/usr/bin/env python3
"""Compare real Cartographer BS maps with the sim lidar-height slice (warehouse frame).

Real runs only cover part of the 95 m hall. Trajectories are mapped cartographer_map ->
warehouse using spawn anchors from bs.json real_run_alignment (not marker_frame).
"""
import json
import math
import os
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "simulation/config/bs.json"
REFERENCE = ROOT / "simulation/reference/bs"
DEFAULT_RUN = Path(os.environ.get("ROS_DATA_ROOT", ROOT.parent / "ros-data")) / (
    "results/real/20261015/"
    "tail_10min_18m_lowered_forks/20261015_004629_tail_10min_18m_forks_down_3cm_wb1385"
)


def rotation(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def segments_in_hall(xy, length, width):
    """Split polyline into in-bounds segments (warehouse x∈[0,L], y∈[0,W])."""
    out = []
    buf = []
    for p in xy:
        inside = 0 <= p[0] <= length and 0 <= p[1] <= width
        if inside:
            buf.append(p)
        else:
            if len(buf) >= 2:
                out.append(np.asarray(buf))
            buf = []
    if len(buf) >= 2:
        out.append(np.asarray(buf))
    return out


def se2_cart_to_warehouse(cart_xy, cfg):
    """Rigid map: warehouse = R^T @ (cart - t), spawn fixed, rotation grid-searched."""
    align = cfg.get("real_run_alignment") or {}
    wh0 = np.asarray(align.get("warehouse_spawn_xy") or cfg["spawn"][:2], float)
    c0 = np.asarray(align.get("cartographer_spawn_xy") or cart_xy[0], float)
    length, width = cfg["hall"]["length"], cfg["hall"]["width"]
    if align.get("rotation_deg") is not None:
        theta = math.radians(float(align["rotation_deg"]))
    else:
        best = None
        for deg in range(-180, 181, 1):
            r = rotation(math.radians(deg))
            t = c0 - r @ wh0
            wh = (r.T @ (cart_xy - t).T).T
            outside = ((wh[:, 0] < 0) | (wh[:, 1] < 0) | (wh[:, 0] > length) | (wh[:, 1] > width)).sum()
            inside = (
                (wh[:, 0] >= 0)
                & (wh[:, 0] <= length)
                & (wh[:, 1] >= 0)
                & (wh[:, 1] <= width)
            ).mean()
            err = float(np.linalg.norm(wh[0] - wh0))
            key = (-int(outside), inside, -err)
            if best is None or key > best[0]:
                best = (key, deg)
        theta = math.radians(best[1])
    r = rotation(theta)
    t = c0 - r @ wh0
    wh = (r.T @ (cart_xy - t).T).T
    return wh, theta, t


def sim_lidar_slice(cfg):
    import xml.etree.ElementTree as ET

    lidar = cfg.get("lidar_scan") or {}
    z = float(lidar.get("height_m", 1.954))
    tol = float(lidar.get("slice_tolerance_m", 0.08))
    res = 0.05
    length, width = cfg["hall"]["length"], cfg["hall"]["width"]
    nx, ny = int(length / res) + 1, int(width / res) + 1
    occ = np.zeros((ny, nx), dtype=bool)

    def rotm(r, p, y):
        cr, sr, cp, sp, cy, sy = (
            math.cos(r),
            math.sin(r),
            math.cos(p),
            math.sin(p),
            math.cos(y),
            math.sin(y),
        )
        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ]
        )

    def pose(element):
        parts = list(map(float, element.findtext("pose", "0 0 0 0 0 0").split()))
        return np.array(parts[:3]), rotm(*parts[3:])

    world = ET.parse(ROOT / "simulation/maps/bs/empty.sdf").getroot().find("world")
    for model in world.findall("model"):
        if model.get("name") == "hall":
            continue
        mt, mr = pose(model)
        for link in model.findall("link"):
            lt, lr = pose(link)
            for col in link.findall("collision"):
                ct, cr = pose(col)
                rr = mr @ lr @ cr
                center = mt + mr @ lt + mr @ lr @ ct
                box = col.find("geometry/box/size")
                cyl = col.find("geometry/cylinder")
                if box is not None:
                    dims = np.array(list(map(float, box.text.split())))
                    ext = np.abs(rr) @ (dims / 2)
                elif cyl is not None:
                    rad = float(cyl.findtext("radius"))
                    length_c = float(cyl.findtext("length"))
                    axis = rr[:, 2]
                    ext = abs(axis) * length_c / 2 + rad * np.sqrt(
                        np.maximum(0, 1 - axis**2)
                    )
                else:
                    continue
                lo, hi = center - ext, center + ext
                if hi[2] < z - tol or lo[2] > z + tol:
                    continue
                i0 = max(0, int(lo[0] / res))
                i1 = min(nx, int(math.ceil(hi[0] / res)))
                j0 = max(0, int(lo[1] / res))
                j1 = min(ny, int(math.ceil(hi[1] / res)))
                occ[j0:j1, i0:i1] = True
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    img = np.where(occ, 0, 255).astype(np.uint8)
    return img, length, width


def main(run_dir=DEFAULT_RUN):
    cfg = json.loads(CONFIG.read_text())
    run_dir = Path(run_dir)
    map_dir = run_dir / "map"
    meta = yaml.safe_load((map_dir / "map.yaml").read_text())
    pgm = np.array(Image.open(map_dir / "map.pgm"))
    cart = np.array(
        [
            [p["x"], p["y"]]
            for p in json.loads((run_dir / "trajectory_robot_axis.json").read_text())[
                "poses"
            ]
        ]
    )
    wh, theta, _t = se2_cart_to_warehouse(cart, cfg)
    sim, length, width = sim_lidar_slice(cfg)
    cov = cfg.get("real_run_alignment", {}).get("coverage_note", "")
    spawn = cfg["spawn"][:2]
    xmax = min(length, max(55.0, float(np.percentile(wh[:, 0], 98)) + 3.0))

    fig, axes = plt.subplots(1, 2, figsize=(18, 7))
    ox, oy, res = meta["origin"]
    rows, cols = pgm.shape
    ext = [ox, ox + cols * res, oy + rows * res, oy]
    ax = axes[0]
    ax.imshow(pgm, cmap="gray_r", origin="upper", extent=ext, aspect="equal")
    ax.set_xlim(ext[0], ext[1])
    ax.set_ylim(ext[2], ext[3])
    ax.plot(cart[:, 0], cart[:, 1], color="#c0392b", lw=0.9, label="trajectory")
    ax.plot(cart[0, 0], cart[0, 1], "o", color="#2980b9", ms=6, label="start")
    ax.set_title(
        "Real Cartographer (partial pass)\n"
        "Слева снизу — вырез туалета, старт рядом",
        fontsize=11,
    )
    ax.set_xlabel("x, m (cartographer_map)")
    ax.set_ylabel("y, m")
    ax.set_aspect("equal")
    ax.legend(fontsize=8)

    ax = axes[1]
    ax.imshow(sim, cmap="gray_r", origin="lower", extent=[0, length, 0, width])
    hall_clip = Rectangle((0, 0), length, width, transform=ax.transData)
    segs = segments_in_hall(wh, length, width)
    for i, seg in enumerate(segs):
        (line,) = ax.plot(
            seg[:, 0],
            seg[:, 1],
            color="#c0392b",
            lw=0.9,
            label="trajectory (in hall)" if i == 0 else None,
        )
        line.set_clip_path(hall_clip)
    ax.plot(spawn[0], spawn[1], "^", color="#2980b9", ms=10, label="spawn")
    rx0, ry0, rx1, ry1 = 0, 0, 12, 4.5
    ax.add_patch(
        plt.Rectangle(
            (rx0, ry0),
            rx1 - rx0,
            ry1 - ry0,
            fill=False,
            edgecolor="#3498db",
            lw=1.2,
            linestyle="--",
            label="restroom footprint",
        )
    )
    ax.set_xlim(0, xmax)
    ax.set_ylim(0, width)
    ax.set_title(
        f"Sim lidar slice z={cfg['lidar_scan']['height_m']} m\n"
        f"Траектория только внутри 0…{length:g}×0…{width:g} m, θ={math.degrees(theta):.1f}°",
        fontsize=11,
    )
    ax.set_xlabel("x, m (warehouse)")
    ax.set_ylabel("y, m")
    ax.set_aspect("equal")
    ax.legend(fontsize=8, loc="upper right")

    fig.suptitle(
        "BS real vs sim — partial real coverage, spawn-aligned overlay\n" + cov,
        fontsize=12,
        y=1.02,
    )
    fig.tight_layout()
    REFERENCE.mkdir(parents=True, exist_ok=True)
    out = REFERENCE / "compare_real_cartographer_vs_sim_lidar_1954m.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    Image.fromarray(sim).save(REFERENCE / "map_lidar_slice_1954m_sim.png")
    print(out)


if __name__ == "__main__":
    main()
