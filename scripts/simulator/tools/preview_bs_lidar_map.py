#!/usr/bin/env python3
"""Render the BS warehouse occupancy at the DePHAN lidar slice (warehouse frame only).

Uses collision + remaining visuals + batched scene meshes (GPU-lidar-style geometry).
Regenerate empty.sdf first: gen_bs.py
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
CONFIG = ROOT / "simulation/config/bs.json"
REFERENCE = ROOT / "simulation/reference/bs"
MESH_DIR = ROOT / "simulation/models/bs_assets/meshes"
RES = 0.05
COLLADA_NS = {"c": "http://www.collada.org/2005/11/COLLADASchema"}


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


def stamp_aabb(
    occ: np.ndarray,
    lo: np.ndarray,
    hi: np.ndarray,
    z: float,
    tol: float,
    nx: int,
    ny: int,
) -> None:
    if hi[2] < z - tol or lo[2] > z + tol:
        return
    i0 = max(0, int(lo[0] / RES))
    i1 = min(nx, int(math.ceil(hi[0] / RES)))
    j0 = max(0, int(lo[1] / RES))
    j1 = min(ny, int(math.ceil(hi[1] / RES)))
    if i1 > i0 and j1 > j0:
        occ[j0:j1, i0:i1] = True


def stamp_primitive(
    occ: np.ndarray,
    element,
    mt,
    mr,
    lt,
    lr,
    z: float,
    tol: float,
    nx: int,
    ny: int,
) -> None:
    ct, cr = pose(element)
    rr = mr @ lr @ cr
    center = mt + mr @ lt + mr @ lr @ ct
    box = element.find("geometry/box/size")
    cyl = element.find("geometry/cylinder")
    if box is not None:
        dims = np.array(list(map(float, box.text.split())))
        ext = np.abs(rr) @ (dims / 2)
    elif cyl is not None:
        rad = float(cyl.findtext("radius"))
        length_c = float(cyl.findtext("length"))
        axis = rr[:, 2]
        ext = abs(axis) * length_c / 2 + rad * np.sqrt(np.maximum(0, 1 - axis**2))
    else:
        return
    stamp_aabb(occ, center - ext, center + ext, z, tol, nx, ny)


def _stamp_segment(
    occ: np.ndarray, p0: np.ndarray, p1: np.ndarray, nx: int, ny: int
) -> None:
    steps = int(max(abs(p1[0] - p0[0]), abs(p1[1] - p0[1])) / RES) + 2
    for t in np.linspace(0.0, 1.0, steps):
        x = p0[0] + t * (p1[0] - p0[0])
        y = p0[1] + t * (p1[1] - p0[1])
        ci, cj = int(x / RES), int(y / RES)
        if 0 <= ci < nx and 0 <= cj < ny:
            occ[cj, ci] = True


def _stamp_triangle_xy(
    occ: np.ndarray, tri: np.ndarray, nx: int, ny: int
) -> None:
    lo = tri[:, :2].min(axis=0)
    hi = tri[:, :2].max(axis=0)
    i0 = max(0, int(lo[0] / RES))
    i1 = min(nx, int(math.ceil(hi[0] / RES)) + 1)
    j0 = max(0, int(lo[1] / RES))
    j1 = min(ny, int(math.ceil(hi[1] / RES)) + 1)
    v0, v1, v2 = tri[:, :2]
    denom = (v1[1] - v2[1]) * (v0[0] - v2[0]) + (v2[0] - v1[0]) * (v0[1] - v2[1])
    if abs(denom) < 1e-12:
        _stamp_segment(occ, v0, v1, nx, ny)
        return
    for j in range(j0, j1):
        y = (j + 0.5) * RES
        for i in range(i0, i1):
            x = (i + 0.5) * RES
            a = ((v1[1] - v2[1]) * (x - v2[0]) + (v2[0] - v1[0]) * (y - v2[1])) / denom
            b = ((v2[1] - v0[1]) * (x - v2[0]) + (v0[0] - v2[0]) * (y - v2[1])) / denom
            c = 1.0 - a - b
            if a >= -1e-6 and b >= -1e-6 and c >= -1e-6:
                occ[j, i] = True


def stamp_triangle_slice(
    occ: np.ndarray,
    tri: np.ndarray,
    z: float,
    tol: float,
    nx: int,
    ny: int,
) -> None:
    zlo, zhi = z - tol, z + tol
    zs = tri[:, 2]
    if zs.max() < zlo or zs.min() > zhi:
        return
    if zs.max() - zs.min() < 1e-4:
        if zlo <= float(zs[0]) <= zhi:
            _stamp_triangle_xy(occ, tri, nx, ny)
        return
    hits: list[np.ndarray] = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        va, vb = tri[a], tri[b]
        za, zb = va[2], vb[2]
        if abs(za - zb) < 1e-9:
            if zlo <= za <= zhi:
                hits.extend([va[:2], vb[:2]])
            continue
        for zcut in (zlo, zhi, z):
            t = (zcut - za) / (zb - za)
            if 0.0 <= t <= 1.0:
                p = va + t * (vb - va)
                hits.append(p[:2])
    if len(hits) >= 2:
        _stamp_segment(occ, hits[0], hits[-1], nx, ny)


def stamp_batch_meshes(occ: np.ndarray, z: float, tol: float, nx: int, ny: int) -> None:
    import xml.etree.ElementTree as ET

    for path in sorted(MESH_DIR.glob("scene_batch_*.dae")):
        root = ET.parse(path).getroot()
        mesh = root.find(".//c:library_geometries/c:geometry/c:mesh", COLLADA_NS)
        if mesh is None:
            continue
        pos_fa = None
        for source in mesh.findall("c:source", COLLADA_NS):
            sid = source.get("id", "")
            if "position" in sid.lower():
                pos_fa = source.find("c:float_array", COLLADA_NS)
                break
        if pos_fa is None or not pos_fa.text:
            continue
        verts = np.array(list(map(float, pos_fa.text.split())), dtype=float).reshape(-1, 3)
        tris_el = mesh.find("c:triangles", COLLADA_NS)
        if tris_el is None:
            continue
        stride = len(tris_el.findall("c:input", COLLADA_NS))
        p_el = tris_el.find("c:p", COLLADA_NS)
        if p_el is None or not p_el.text:
            continue
        indices = list(map(int, p_el.text.split()))
        for i in range(0, len(indices), 3 * stride):
            tri = verts[
                [indices[i], indices[i + stride], indices[i + 2 * stride]]
            ]
            stamp_triangle_slice(occ, tri, z, tol, nx, ny)


def raster_lidar_slice(cfg: dict) -> tuple[np.ndarray, float, float, float]:
    import xml.etree.ElementTree as ET

    lidar = cfg.get("lidar_scan") or {}
    z = float(lidar.get("height_m", 1.954))
    tol = float(lidar.get("slice_tolerance_m", 0.08))
    length, width = cfg["hall"]["length"], cfg["hall"]["width"]
    nx, ny = int(length / RES) + 1, int(width / RES) + 1
    occ = np.zeros((ny, nx), dtype=bool)

    world = ET.parse(ROOT / "simulation/maps/bs/empty.sdf").getroot().find("world")
    for model in world.findall("model"):
        if model.get("name") == "bs_visual_batches":
            continue
        mt, mr = pose(model)
        for link in model.findall("link"):
            lt, lr = pose(link)
            for tag in ("collision", "visual"):
                for prim in link.findall(tag):
                    if prim.find("geometry/mesh") is not None:
                        continue
                    stamp_primitive(occ, prim, mt, mr, lt, lr, z, tol, nx, ny)

    stamp_batch_meshes(occ, z, tol, nx, ny)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    pgm = np.where(occ, 0, 254).astype(np.uint8)
    return pgm, length, width, z


def save_ros_map(pgm: np.ndarray, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(pgm).save(out_dir / "map.pgm")
    (out_dir / "map.yaml").write_text(
        "\n".join(
            [
                "image: map.pgm",
                f"resolution: {RES}",
                "origin: [0.0, 0.0, 0.0]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.196",
                "",
            ]
        ),
        encoding="utf-8",
    )


def render_png(
    pgm: np.ndarray,
    cfg: dict,
    length: float,
    width: float,
    z: float,
    path: Path,
) -> None:
    spawn = cfg["spawn"][:2]
    rb = (cfg.get("static_plan") or {}).get("restroom", {}).get(
        "bounds", [0, 0, 12, 4.5]
    )
    rx0, ry0, rx1, ry1 = rb

    fig_w = max(18.0, length / 3.2)
    fig, ax = plt.subplots(figsize=(fig_w, 5.2))
    ax.imshow(
        pgm,
        cmap="gray",
        origin="lower",
        extent=[0, length, 0, width],
        vmin=0,
        vmax=255,
        interpolation="nearest",
    )
    ax.add_patch(
        Rectangle(
            (rx0, ry0),
            rx1 - rx0,
            ry1 - ry0,
            fill=False,
            edgecolor="#2980b9",
            lw=1.2,
            linestyle="--",
            label="туалет",
        )
    )
    ax.plot(spawn[0], spawn[1], "^", color="#c0392b", ms=10, label="spawn")
    ax.set_xlim(0, length)
    ax.set_ylim(0, width)
    ax.set_xlabel("X, m (0 = запад, 95 = восток)")
    ax.set_ylabel("Y, m (0 = юг, 30 = север)")
    ax.set_title(
        f"BS — наша lidar-карта, z = {z:g} m (±{cfg['lidar_scan']['slice_tolerance_m']} m), "
        f"весь зал {length:g}×{width:g} m\n"
        "collision + visuals + batched meshes",
        fontsize=12,
    )
    ax.grid(True, alpha=0.12, color="#888")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)


def main() -> None:
    cfg = json.loads(CONFIG.read_text())
    pgm, length, width, z = raster_lidar_slice(cfg)
    REFERENCE.mkdir(parents=True, exist_ok=True)
    ros_dir = REFERENCE / "lidar_slice_1954m"
    save_ros_map(pgm, ros_dir)

    out = REFERENCE / "our_lidar_map_1954m.png"
    render_png(pgm, cfg, length, width, z, out)
    Image.fromarray(pgm).save(REFERENCE / "map_lidar_slice_1954m_sim.pgm")
    print(out)
    print(ros_dir / "map.pgm")


if __name__ == "__main__":
    main()
