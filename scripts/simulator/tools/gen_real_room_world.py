#!/usr/bin/env python3
"""Build the measured-room Gazebo world from the shared ground truth."""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[3]
_SRC = _ROOT / "src"
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))
from fliftbot_sim.support.real_room_gt import (  # noqa: E402
    BOARD,
    BOARD_FEET,
    BOARD_STEMS,
    CAB,
    CARGO_PALLET_POSE,
    COL1_W_BOT,
    COL1_W_TOP,
    COL1_X,
    COL2_W_BOT,
    COL2_W_TOP,
    COL2_X,
    COL_PROTRUDE,
    CUT_H,
    CUT_W,
    DESK_K1_H,
    DESK_K1_SPINE,
    DESK_K1_Y0,
    DISHWASHER,
    DOOR,
    FL1_POSE,
    FL2_POSE,
    FOAM_BOT,
    FOAM_TOP,
    FRIDGE,
    HEATERS,
    PANEL1,
    PANEL2,
    PALLET_WALL_POSE,
    PILLAR_SW,
    PIPE1,
    PIPE2,
    ROOM_X,
    ROOM_Y,
    SHELF_BOT,
    SHELF_RIGHT_BOTS,
    SHELF_RIGHT_TOP,
    SHELF_TOP,
    SINK,
    SPOOL,
    TABLE_DOOR,
    TABLE_SW,
    WALL_CAB1,
    WALL_CAB2,
    WIN_DEPTH,
    WIN_GLASS,
    WIN_STREET,
    WIN_Z0,
    WINDOWS,
    TV_FOOT,
    TV_SCREEN,
    TV_STEM,
    load_ceiling_labels,
    pallet_zone_tape_rects,
    window_sill_rects,
    TV_TABLE,
)

OUT = _ROOT / "simulation" / "maps" / "room" / "world.sdf"
ROOM_LABELS_JSON = _ROOT / "simulation" / "maps" / "room" / "labels2coords.json"

WALL_T = 0.15
CEILING_UNDERSIDE_Z = 3.03
WALL_H = CEILING_UNDERSIDE_Z
WIN_OPEN_H = 1.60  # glass from sill 0.80 → 2.40 (covers up lidar @ 1.60)
WIN_TOP = WIN_Z0 + WIN_OPEN_H
NORTH_T = WIN_DEPTH + WIN_GLASS + WIN_STREET  # 0.47 m outer envelope
CEILING_THICKNESS = 0.06
CEILING_TILE_M = 0.12
CEILING_MARKER_RADIUS_M = 0.05

# flifltbot: origin = rear ICR; +X = head. Face +Y (north) in the east aisle.
FLIFLTBOT_POSE = (15.05, 1.35, 0.0, 0.0, 0.0, 1.5708)
# The floor pallet is movable clutter and is not part of the room geometry
# used for mapping.  It can be restored for a clutter regression test with
# ROOM_INCLUDE_FLOOR_PALLET=1.
INCLUDE_FLOOR_PALLET = os.environ.get('ROOM_INCLUDE_FLOOR_PALLET', '0') == '1'


def _mat(ambient: str, diffuse: str | None = None) -> str:
    d = diffuse or ambient
    return (
        f"<material><ambient>{ambient}</ambient>"
        f"<diffuse>{d}</diffuse></material>"
    )


def box(
    name: str,
    x: float,
    y: float,
    z0: float,
    w: float,
    d: float,
    h: float,
    color: str,
    *,
    collision: bool = True,
    transparency: str | None = None,
) -> str:
    cx, cy, cz = x + w / 2.0, y + d / 2.0, z0 + h / 2.0
    col = ""
    if collision:
        col = (
            f"<collision name=\"c\"><geometry><box>"
            f"<size>{w:.5f} {d:.5f} {h:.5f}</size></box></geometry></collision>\n        "
        )
    tr = transparency if transparency is not None else ("0.65" if not collision else "0")
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.5f} {cy:.5f} {cz:.5f} 0 0 0</pose>
      <link name="link">
        {col}<visual name="v">
          <geometry><box><size>{w:.5f} {d:.5f} {h:.5f}</size></box></geometry>
          {_mat(color)}
          <transparency>{tr}</transparency>
        </visual>
      </link>
    </model>"""


def box_yaw(
    name: str,
    cx: float,
    cy: float,
    z0: float,
    w: float,
    d: float,
    h: float,
    yaw: float,
    color: str,
    *,
    collision: bool = True,
) -> str:
    cz = z0 + h / 2.0
    col = ""
    if collision:
        col = (
            f"<collision name=\"c\"><geometry><box>"
            f"<size>{w:.5f} {d:.5f} {h:.5f}</size></box></geometry></collision>\n        "
        )
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.5f} {cy:.5f} {cz:.5f} 0 0 {yaw:.5f}</pose>
      <link name="link">
        {col}<visual name="v">
          <geometry><box><size>{w:.5f} {d:.5f} {h:.5f}</size></box></geometry>
          {_mat(color)}
        </visual>
      </link>
    </model>"""


def write_ellipse_stl(path: Path, rx: float, ry: float, h: float, n: int = 48) -> None:
    """Elliptical prism centered at origin, z in [-h/2, h/2]."""
    path.parent.mkdir(parents=True, exist_ok=True)
    ring = [
        (rx * math.cos(2 * math.pi * i / n), ry * math.sin(2 * math.pi * i / n))
        for i in range(n)
    ]
    z0, z1 = -h / 2.0, h / 2.0

    def tri(a, b, c) -> str:
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        return (
            f"  facet normal {nx:.6f} {ny:.6f} {nz:.6f}\n"
            f"    outer loop\n"
            f"      vertex {a[0]:.6f} {a[1]:.6f} {a[2]:.6f}\n"
            f"      vertex {b[0]:.6f} {b[1]:.6f} {b[2]:.6f}\n"
            f"      vertex {c[0]:.6f} {c[1]:.6f} {c[2]:.6f}\n"
            f"    endloop\n"
            f"  endfacet\n"
        )

    chunks = ["solid ellipse_prism\n"]
    for i in range(n):
        ax, ay = ring[i]
        bx, by = ring[(i + 1) % n]
        a0, b0 = (ax, ay, z0), (bx, by, z0)
        a1, b1 = (ax, ay, z1), (bx, by, z1)
        o0, o1 = (0.0, 0.0, z0), (0.0, 0.0, z1)
        chunks.append(tri(o0, b0, a0))  # bottom, outward −Z
        chunks.append(tri(o1, a1, b1))  # top, outward +Z
        chunks.append(tri(a0, b0, b1))
        chunks.append(tri(a0, b1, a1))
    chunks.append("endsolid ellipse_prism\n")
    path.write_text("".join(chunks), encoding="ascii")


def ellipse_prism(
    name: str,
    cx: float,
    cy: float,
    z0: float,
    rx: float,
    ry: float,
    h: float,
    color: str,
) -> str:
    """Axis-aligned elliptical prism (mesh). Cylinder+scale is ignored by Gazebo collision."""
    mesh_path = _ROOT / "simulation" / "models" / "tv_table" / "meshes" / "ellipse.stl"
    write_ellipse_stl(mesh_path, rx, ry, h)
    cz = z0 + h / 2.0
    uri = "model://tv_table/meshes/ellipse.stl"
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.5f} {cy:.5f} {cz:.5f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><mesh><uri>{uri}</uri></mesh></geometry></collision>
        <visual name="v">
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
          {_mat(color)}
        </visual>
      </link>
    </model>"""


def cyl(
    name: str,
    cx: float,
    cy: float,
    z0: float,
    radius: float,
    h: float,
    color: str,
) -> str:
    cz = z0 + h / 2.0
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{cx:.5f} {cy:.5f} {cz:.5f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><cylinder><radius>{radius:.5f}</radius><length>{h:.5f}</length></cylinder></geometry></collision>
        <visual name="v">
          <geometry><cylinder><radius>{radius:.5f}</radius><length>{h:.5f}</length></cylinder></geometry>
          {_mat(color)}
        </visual>
      </link>
    </model>"""


def desk_boxes() -> list[tuple[str, float, float, float, float, float, float]]:
    """Orthogonal desk against K1 → a few AABBs (same polygon as GT)."""
    x0, y0 = DESK_K1_SPINE, DESK_K1_Y0
    y_bot = y0 - 1.15 - 0.82 - 0.80 - 0.82 - 0.20
    return [
        ("desk_body", x0 - 2.40, y_bot, 0.0, 2.40, y0 - y_bot, DESK_K1_H),
        ("desk_bay1", x0, y0 - 1.15 - 0.82, 0.0, 0.76, 0.82, DESK_K1_H),
        ("desk_bay2", x0, y0 - 1.15 - 0.82 - 0.80 - 0.82, 0.0, 0.82, 0.82, DESK_K1_H),
    ]


def walls() -> list[str]:
    c = "0.82 0.82 0.85 1"
    out: list[str] = []
    # West (inner x=0), from cut to north
    out.append(box("wall_west", -WALL_T, CUT_H, 0.0, WALL_T, ROOM_Y - CUT_H, WALL_H, c))
    # Cut inner faces (outside the L)
    out.append(box("wall_cut_east", CUT_W - WALL_T, 0.0, 0.0, WALL_T, CUT_H, WALL_H, c))
    out.append(box("wall_cut_north", 0.0, CUT_H - WALL_T, 0.0, CUT_W, WALL_T, WALL_H, c))
    # East (inner x=ROOM_X)
    out.append(box("wall_east", ROOM_X, 0.0, 0.0, WALL_T, ROOM_Y, WALL_H, c))

    # South wall with door recess (inner y=0, recess outward)
    dx0, dx1 = float(DOOR["x"]), float(DOOR["x"] + DOOR["w"])
    rec = float(DOOR["recess"])
    out.append(box("wall_south_w", CUT_W, -WALL_T, 0.0, dx0 - CUT_W, WALL_T, WALL_H, c))
    out.append(box("wall_south_e", dx1, -WALL_T, 0.0, ROOM_X - dx1, WALL_T, WALL_H, c))
    out.append(box("door_jamb_e", dx1, -rec, 0.0, WALL_T, rec, WALL_H, c))
    out.append(box("door_jamb_w", dx0 - WALL_T, -rec, 0.0, WALL_T, rec, WALL_H, c))
    out.append(box("door_back", dx0, -rec - WALL_T, 0.0, dx1 - dx0, WALL_T, WALL_H, c))

    # North: continuous sill (low lidar), piers (incl. 10 cm street layer), lintel.
    # Window openings: glass is visual-only so the lidar beam goes through.
    wins = sorted(WINDOWS, key=lambda w: w["x"])
    out.append(box("wall_north_sill", 0.0, ROOM_Y, 0.0, ROOM_X, WALL_T, WIN_Z0, c))
    out.append(
        box("wall_north_lintel", 0.0, ROOM_Y, WIN_TOP, ROOM_X, NORTH_T, WALL_H - WIN_TOP, c)
    )
    xs = [0.0]
    for w in wins:
        xs.append(float(w["x"]))
        xs.append(float(w["x"] + w["w"]))
    xs.append(ROOM_X)
    for i in range(0, len(xs) - 1, 2):
        x0, x1 = xs[i], xs[i + 1]
        if x1 - x0 < 1e-6:
            continue
        out.append(
            box(
                f"wall_north_pier_{i}",
                x0,
                ROOM_Y,
                WIN_Z0,
                x1 - x0,
                NORTH_T,
                WIN_TOP - WIN_Z0,
                c,
            )
        )

    glass_c = "0.45 0.72 0.85 1"
    niche_t = 0.04
    for i, w in enumerate(wins):
        wx, ww = float(w["x"]), float(w["w"])
        # niche side walls (opening band)
        out.append(
            box(
                f"win{i}_niche_w",
                wx - niche_t,
                ROOM_Y,
                WIN_Z0,
                niche_t,
                WIN_DEPTH,
                WIN_OPEN_H,
                c,
            )
        )
        out.append(
            box(
                f"win{i}_niche_e",
                wx + ww,
                ROOM_Y,
                WIN_Z0,
                niche_t,
                WIN_DEPTH,
                WIN_OPEN_H,
                c,
            )
        )
        out.append(
            box(
                f"win{i}_glass",
                wx,
                ROOM_Y + WIN_DEPTH,
                WIN_Z0,
                ww,
                WIN_GLASS,
                WIN_OPEN_H,
                glass_c,
                collision=False,
            )
        )
    # Inner + niche sill: top at window height, hides the niche hole.
    sill_c = "0.72 0.62 0.48 1"
    for i, r in enumerate(window_sill_rects()):
        out.append(
            box(
                f"win{i}_sill",
                r["x"],
                r["y"],
                r["z0"],
                r["w"],
                r["d"],
                r["h"],
                sill_c,
            )
        )
    return out


def furniture() -> list[str]:
    wood = "0.55 0.42 0.28 1"
    cab = "0.42 0.44 0.48 1"
    metal = "0.50 0.52 0.55 1"
    foam = "0.75 0.55 0.20 1"
    dyn = "0.70 0.22 0.18 1"
    out: list[str] = []

    def add(name, r, color, z0=None, h=None, collision=True):
        z = float(r.get("z0", 0.0) if z0 is None else z0)
        hh = float(r.get("h", 1.0) if h is None else h)
        out.append(
            box(
                name, r["x"], r["y"], z, r["w"], r["d"], hh, color,
                collision=collision,
                transparency="0" if not collision else None,
            )
        )

    add("cab_south", CAB, cab)
    add("table_door", TABLE_DOOR, wood)
    add("shelf_bot", SHELF_BOT, cab)
    add("panel1", PANEL1, metal)
    add("panel2", PANEL2, metal)
    add("foam_bot", FOAM_BOT, foam)
    add("foam_top", FOAM_TOP, foam)
    add("table_sw", TABLE_SW, wood)
    add("fridge", FRIDGE, metal)
    add("wall_cab1", WALL_CAB1, cab)
    add("wall_cab2", WALL_CAB2, cab)
    add("board_panel", BOARD, "0.88 0.88 0.90 1")
    for i, s in enumerate(BOARD_STEMS):
        add(f"board_stem_{i}", s, "0.55 0.55 0.58 1")
    for i, f in enumerate(BOARD_FEET):
        add(f"board_foot_{i}", f, "0.55 0.55 0.58 1")
    add("sink", SINK, metal)
    add("dishwasher", DISHWASHER, metal)
    add("shelf_top", SHELF_TOP, cab)
    for i, r in enumerate(SHELF_RIGHT_BOTS):
        add(f"shelf_right_39_{i}", r, cab)
    add("shelf_right_30", SHELF_RIGHT_TOP, cab)
    for i, htr in enumerate(HEATERS):
        add(f"heater_{i}", htr, "0.78 0.32 0.22 1")

    tv_black = "0.12 0.12 0.14 1"
    tv_stand = "0.28 0.28 0.30 1"
    for name, part, color in (
        ("tv_screen", TV_SCREEN, tv_black),
        ("tv_stem", TV_STEM, tv_stand),
        ("tv_foot", TV_FOOT, tv_stand),
    ):
        out.append(
            box_yaw(
                name,
                part["cx"],
                part["cy"],
                part["z0"],
                part["w"],
                part["d"],
                part["h"],
                part["yaw"],
                color,
            )
        )

    out.append(
        ellipse_prism(
            "tv_table",
            TV_TABLE["cx"],
            TV_TABLE["cy"],
            TV_TABLE["z0"],
            TV_TABLE["rx"],
            TV_TABLE["ry"],
            TV_TABLE["h"],
            wood,
        )
    )

    for cx, wb, wt, tag in (
        (COL1_X, COL1_W_BOT, COL1_W_TOP, "k1"),
        (COL2_X, COL2_W_BOT, COL2_W_TOP, "k2"),
    ):
        out.append(box(f"col_{tag}_s", cx, 0.0, 0.0, wb, COL_PROTRUDE, WALL_H, cab))
        out.append(
            box(f"col_{tag}_n", cx, ROOM_Y - COL_PROTRUDE, 0.0, wt, COL_PROTRUDE, WALL_H, cab)
        )

    for name, p in (("pipe1", PIPE1), ("pipe2", PIPE2)):
        r = p["d"] / 2.0
        out.append(cyl(name, p["x"] + r, r, p["z0"], r, p["h"], metal))

    sw = PILLAR_SW
    out.append(cyl("pillar_sw", sw["cx"], sw["cy"], 0.0, sw["r"], sw["h"], cab))

    for name, x, y, z0, w, d, h in desk_boxes():
        out.append(box(name, x, y, z0, w, d, h, wood))

    tape = "0.92 0.78 0.12 1"
    for i, r in enumerate(pallet_zone_tape_rects()):
        add(f"pallet_tape_{i}", r, tape, collision=False)
    add("spool", SPOOL, dyn)
    return out


def ceiling() -> list[str]:
    """L-shaped ceiling with 12 cm image tiles over the measured tag centers."""
    out = [
        box(
            "ceiling_main", 0.0, CUT_H, CEILING_UNDERSIDE_Z,
            ROOM_X, ROOM_Y - CUT_H, CEILING_THICKNESS,
            "0.78 0.80 0.82 1",
        ),
        box(
            "ceiling_south", CUT_W, 0.0, CEILING_UNDERSIDE_Z,
            ROOM_X - CUT_W, CUT_H, CEILING_THICKNESS,
            "0.78 0.80 0.82 1",
        ),
    ]

    # Use the navigation package's exact Hamming marker encoding. The creator
    # draws a 10 cm diameter circular mark; placing it on a 12 cm white square
    # gives the specified 1 cm margin on each side.
    import cv2
    import numpy as np

    navigation_labels_dir = _ROOT / "scripts" / "simulator" / "tools" / "navigation_labels"
    if str(navigation_labels_dir) not in sys.path:
        sys.path.insert(0, str(navigation_labels_dir))
    from creator import Marker  # noqa: PLC0415

    marker_dir = _ROOT / "simulation" / "maps" / "room" / "markers"
    marker_dir.mkdir(parents=True, exist_ok=True)
    image_px = 1200
    circle_px = round(image_px * (2.0 * CEILING_MARKER_RADIUS_M) / CEILING_TILE_M)
    marker_radius_px = circle_px // 2
    margin_px = (image_px - circle_px) // 2

    for record in load_ceiling_labels(ROOM_LABELS_JSON):
        marker_id = int(record["id"])
        marker = Marker(
            code=marker_id,
            radius=marker_radius_px,
            bits=16,
            center_type="slice",
            encode_1_to="black",
            use_hamming=True,
        )
        tile = np.full((image_px, image_px, 3), 255, dtype=np.uint8)
        tile[
            margin_px:margin_px + circle_px,
            margin_px:margin_px + circle_px,
        ] = marker.image
        image_path = marker_dir / f"{marker_id}.png"
        if not cv2.imwrite(str(image_path), tile):
            raise OSError(f"Could not write ceiling marker texture: {image_path}")

        x, y, z = record["xyz_m"]
        texture_uri = f"model://room/markers/{marker_id}.png"
        out.append(
            f"""
    <model name="ceiling_marker_{marker_id}">
      <static>true</static>
      <pose>{x:.5f} {y:.5f} {z - 0.001:.5f} 0 0 0</pose>
      <link name="link">
        <visual name="tile">
          <geometry><plane><normal>0 0 -1</normal><size>{CEILING_TILE_M:.3f} {CEILING_TILE_M:.3f}</size></plane></geometry>
          <material>
            <ambient>1 1 1 1</ambient>
            <diffuse>1 1 1 1</diffuse>
            <pbr><metal><albedo_map>{texture_uri}</albedo_map></metal></pbr>
          </material>
        </visual>
      </link>
    </model>"""
        )
    return out


def build() -> str:
    cx, cy, cz, rr, rp, ry = FLIFLTBOT_POSE
    cam = f"{ROOM_X / 2:.2f} -3.50 7.00 0 0.70 1.57"
    parts = [
        '<?xml version="1.0"?>',
        "<!-- Generated by scripts/gen_real_room_world.py from fliftbot_sim.support.real_room_gt. -->",
        '<sdf version="1.9">',
        '  <world name="real_room">',
        """    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.85 0.85 0.80 1</diffuse>
      <direction>-0.25 0.15 -1</direction>
    </light>
    <light type="point" name="ceiling">
      <cast_shadows>false</cast_shadows>
      <pose>8.23 3.28 2.85 0 0 0</pose>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <attenuation><range>28</range><linear>0.04</linear></attenuation>
    </light>
    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.62 0.70 0.78 1</background>
      <shadows>false</shadows>
    </scene>
    <gui fullscreen="0">
      <plugin filename="GzScene3D" name="3D View">
        <ignition-gui>
          <title>3D View</title>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </ignition-gui>
        <engine>ogre2</engine>
        <scene>scene</scene>
        <camera_pose>"""
        + cam
        + """</camera_pose>
      </plugin>
    </gui>
    <model name="ground_plane">
      <static>true</static>
      <pose>8.23 3.28 0 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><plane><normal>0 0 1</normal><size>24 14</size></plane></geometry>
        </collision>
        <visual name="v">
          <geometry><plane><normal>0 0 1</normal><size>24 14</size></plane></geometry>
          <material><ambient>0.72 0.70 0.66 1</ambient><diffuse>0.72 0.70 0.66 1</diffuse></material>
        </visual>
      </link>
    </model>""",
    ]
    parts.extend(walls())
    parts.extend(furniture())
    parts.extend(ceiling())
    def _inc(name: str, uri: str, pose: tuple) -> str:
        x, y, z, rr, rp, ry = pose
        return (
            f"""
    <include>
      <uri>{uri}</uri>
      <name>{name}</name>
      <pose>{x:.5f} {y:.5f} {z:.5f} {rr:.5f} {rp:.5f} {ry:.5f}</pose>
    </include>"""
        )

    if INCLUDE_FLOOR_PALLET:
        parts.append(_inc("euro_pallet_s", "model://euro_pallet", CARGO_PALLET_POSE))
    parts.append(_inc("pallet_wall_side", "model://pallet", PALLET_WALL_POSE))
    parts.append(_inc("flifltbot_parked_e", "model://flifltbot_parked", FL2_POSE))
    parts.append(
        f"""
    <include>
      <uri>model://flifltbot</uri>
      <name>flifltbot</name>
      <pose>{cx:.5f} {cy:.5f} {cz:.5f} {rr:.5f} {rp:.5f} {ry:.5f}</pose>
    </include>
  </world>
</sdf>
"""
    )
    return "\n".join(parts)


def main() -> None:
    from make_flifltbot_parked import main as make_parked

    make_parked()
    sdf = build()
    OUT.write_text(sdf, encoding="utf-8")
    n = sdf.count("<model ")
    print(f"Wrote {OUT} ({n} models, room {ROOM_X:.3f}×{ROOM_Y:.3f} m)")


if __name__ == "__main__":
    main()
