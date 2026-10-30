#!/usr/bin/env python3
"""Build a room_real drive_path.jsonl from nav_* pose.

Smoothing kills ceiling-tag yaw jitter. Near the yellow pallet tapes the
path is pulled onto the bay centerline so the tines sit on the tape center.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))

from fliftbot_sim.support.real_room_gt import (
    CEILING_ORIGIN_X_M,
    CEILING_ORIGIN_Y_M,
    PALLET_ZONE_E,
    PALLET_ZONE_S,
)

# Origin = rear ICR. Tines run toward +X (mast); tips ≈ −0.185.
# Mid-tine on the tape center is the visual "forks in the yellow box".
_TINE_MID_BODY_X = 0.37


_MSK = timezone(timedelta(hours=3))


def timestamp(value: str) -> float:
    """Parse robot logger time as Europe/Moscow (UTC+3)."""
    return datetime.strptime(value, '%Y_%m_%d_%H_%M_%S_%f').replace(
        tzinfo=_MSK).timestamp()


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def lerp_angle(a: float, b: float, w: float) -> float:
    return wrap(a + w * wrap(b - a))


def tag_pose_to_room(x: float, y: float, yaw: float) -> tuple[float, float, float]:
    return (
        CEILING_ORIGIN_X_M + y,
        CEILING_ORIGIN_Y_M - x,
        wrap(yaw - math.pi / 2.0),
    )


def box_filter(values: list[float], window: int) -> list[float]:
    half = max(1, window) // 2
    n = len(values)
    out = []
    for i in range(n):
        sl = values[max(0, i - half): min(n, i + half + 1)]
        out.append(sum(sl) / len(sl))
    return out


def zone_center(z: dict) -> tuple[float, float]:
    return z['x'] + z['w'] / 2.0, z['y'] + z['d'] / 2.0


def dock_specs() -> list[dict]:
    """Square-up: heading ±90°, tine midpoint on the yellow-tape center."""
    scx, scy = zone_center(PALLET_ZONE_S)
    ecx, ecy = zone_center(PALLET_ZONE_E)
    return [
        {
            'name': 'south',
            'yaw': math.pi / 2.0,
            'ox': scx,
            'oy': scy - _TINE_MID_BODY_X,
            'cx': scx,
            'cy': scy,
            'y0': PALLET_ZONE_S['y'] - 0.15,
            'y1': PALLET_ZONE_S['y'] + PALLET_ZONE_S['d'] + 0.55,
        },
        {
            'name': 'north',
            'yaw': -math.pi / 2.0,
            'ox': ecx,
            'oy': ecy + _TINE_MID_BODY_X,
            'cx': ecx,
            'cy': ecy,
            'y0': PALLET_ZONE_E['y'] - 0.55,
            'y1': PALLET_ZONE_E['y'] + PALLET_ZONE_E['d'] + 0.15,
        },
    ]


def pull_onto_docks(xs, ys, yaws) -> None:
    """Inside each bay, blend onto the centerline; stronger near square-up."""
    for dock in dock_specs():
        for i, (x, y, yaw) in enumerate(zip(xs, ys, yaws)):
            if not (dock['y0'] <= y <= dock['y1']):
                continue
            if abs(wrap(yaw - dock['yaw'])) > math.radians(25.0):
                continue
            dist = math.hypot(x - dock['ox'], y - dock['oy'])
            w = max(0.0, min(1.0, 1.0 - dist / 2.2))
            w = w * w * (3.0 - 2.0 * w)
            xs[i] = x + w * (dock['ox'] - x)
            # Keep nav insertion depth; only nudge the last half-meter in y.
            if dist < 0.70:
                ys[i] = y + 0.55 * w * (dock['oy'] - y)
            yaws[i] = lerp_angle(yaw, dock['yaw'], min(1.0, 0.85 * w + 0.15))


def motion_yaw(xs, ys, yaws, ts) -> list[float]:
    out = list(yaws)
    for i in range(len(xs) - 1):
        dt = max(1e-3, ts[i + 1] - ts[i])
        dx, dy = xs[i + 1] - xs[i], ys[i + 1] - ys[i]
        speed = math.hypot(dx, dy) / dt
        if speed < 0.06:
            continue
        move = math.atan2(dy, dx)
        if abs(wrap(move - yaws[i])) > math.pi / 2.0:
            move = wrap(move + math.pi)
        out[i] = lerp_angle(yaws[i], move, 0.45)
    out[-1] = out[-2]
    return out


_WHEELBASE_M = 1.410


def bicycle_twist(enc_v: float, enc_dgr_deg: float) -> tuple[float, float]:
    """Body vx,wz from measured wheel speed. Sim body_vx = -enc_v."""
    steer = math.radians(enc_dgr_deg)
    vx = -float(enc_v)
    wz = -float(enc_v) * math.sin(steer) / _WHEELBASE_M
    return vx, wz


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--encoder', required=True)
    ap.add_argument('--logger', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--typical-out', default='')
    ap.add_argument('--smooth-window', type=int, default=9)
    args = ap.parse_args()
    encoder = [
        json.loads(line)
        for line in Path(args.encoder).read_text().splitlines()
        if line.strip()
    ]
    t0 = float(encoder[0]['enc_unix'])
    t1 = float(encoder[-1]['enc_unix'])
    rows = []
    prev = None
    with Path(args.logger).open(newline='') as stream:
        for row in csv.DictReader(stream):
            enc_t_raw = row.get('enc_t', '') or row.get('t', '')
            nav_t = row.get('nav_t', '')
            if (
                not enc_t_raw or enc_t_raw.startswith('1970_')
                or not nav_t or nav_t.startswith('1970_')
            ):
                continue
            try:
                t = timestamp(enc_t_raw)
                nav_dgr = float(row['nav_dgr'])
                nav_x = float(row['nav_x'])
                nav_y = float(row['nav_y'])
                enc_v = float(row['enc_v'])
                enc_dgr = float(row['enc_dgr'])
            except (KeyError, TypeError, ValueError):
                continue
            if nav_dgr <= -0.999 and nav_x == 0.0 and nav_y == 0.0:
                continue
            # encoder.jsonl uses Unix UTC; logger enc_t is local UTC+3.
            if not (t0 - 0.5 <= t <= t1 + 0.5):
                continue
            key = (round(nav_x, 3), round(nav_y, 3), round(nav_dgr, 2))
            if key == prev:
                continue
            prev = key
            rows.append((t, nav_x, nav_y, math.radians(nav_dgr), enc_v, enc_dgr))
    if len(rows) < 2:
        raise SystemExit('not enough nav_* poses in the encoder window')

    ts, xs, ys, yaws, enc_vs, enc_dgrs = [], [], [], [], [], []
    for t, x, y, yaw, enc_v, enc_dgr in rows:
        rx, ry, ra = tag_pose_to_room(x, y, yaw)
        ts.append(t)
        xs.append(rx)
        ys.append(ry)
        yaws.append(ra)
        enc_vs.append(enc_v)
        enc_dgrs.append(enc_dgr)

    unwrapped = [yaws[0]]
    for yaw in yaws[1:]:
        unwrapped.append(unwrapped[-1] + wrap(yaw - unwrapped[-1]))
    win = max(3, args.smooth_window)
    xs = box_filter(xs, win)
    ys = box_filter(ys, win)
    yaws = box_filter(unwrapped, win)
    pull_onto_docks(xs, ys, yaws)
    yaws = motion_yaw(xs, ys, yaws, ts)
    unwrapped = [yaws[0]]
    for yaw in yaws[1:]:
        unwrapped.append(unwrapped[-1] + wrap(yaw - unwrapped[-1]))
    yaws = [wrap(v) for v in box_filter(unwrapped, 5)]
    vxs, wzs = [], []
    for enc_v, enc_dgr in zip(enc_vs, enc_dgrs):
        vx, wz = bicycle_twist(enc_v, enc_dgr)
        vxs.append(vx)
        wzs.append(wz)

    waypoints = []
    for t, x, y, yaw, vx, wz, enc_v, enc_dgr in zip(
            ts, xs, ys, yaws, vxs, wzs, enc_vs, enc_dgrs):
        waypoints.append({
            't': round(t, 3),
            'x': round(x, 4),
            'y': round(y, 4),
            'yaw': round(yaw, 5),
            'vx': round(max(-0.55, min(0.55, vx)), 4),
            'wz': round(max(-0.6, min(0.6, wz)), 4),
            'enc_v': round(enc_v, 4),
            'enc_dgr': round(enc_dgr, 3),
        })
    # The recording starts about 15 s before the first actual drive command.
    # Keeping that prefix makes a speed-limited replay appear frozen for over
    # 30 s.  Start at the last stationary sample immediately preceding motion.
    first_motion = next(
        (i for i, wp in enumerate(waypoints)
         if abs(wp['vx']) > 0.02 or abs(wp['wz']) > 0.04),
        0,
    )
    if first_motion > 1:
        waypoints = waypoints[first_motion - 1:]
        waypoints[0]['t'] = round(waypoints[1]['t'] - 0.05, 3)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    text = ''.join(json.dumps(wp) + '\n' for wp in waypoints)
    out.write_text(text)
    docks = {
        d['name']: {
            'origin': [round(d['ox'], 3), round(d['oy'], 3)],
            'tape_center': [round(d['cx'], 3), round(d['cy'], 3)],
            'yaw_deg': round(math.degrees(d['yaw']), 1),
        }
        for d in dock_specs()
    }
    meta = {
        'frame': 'room_real GT (SW origin, +X east, +Y north)',
        'pose_source': 'smoothed nav_x, nav_y, nav_dgr + bay centerline pull',
        'twist_source': 'bicycle model from logger enc_v/enc_dgr (body_vx=-enc_v)',
        'transform': 'gt_x = 11.685 + nav_y; gt_y = 3.525 - nav_x; yaw_gt = nav_dgr - 90deg',
        'source_encoder': str(Path(args.encoder).resolve()),
        'source_logger': str(Path(args.logger).resolve()),
        'samples': len(waypoints),
        'duration_s': waypoints[-1]['t'] - waypoints[0]['t'],
        'start': {k: waypoints[0][k] for k in ('x', 'y', 'yaw')},
        'end': {k: waypoints[-1][k] for k in ('x', 'y', 'yaw')},
        'pallet_docks': docks,
        'smooth_window': win,
    }
    (out.parent / 'drive_path.meta.json').write_text(json.dumps(meta, indent=2) + '\n')
    if args.typical_out:
        typical = Path(args.typical_out)
        typical.parent.mkdir(parents=True, exist_ok=True)
        typical.write_text(text)
        (typical.parent / (typical.stem + '.meta.json')).write_text(
            json.dumps(meta, indent=2) + '\n')
    print(json.dumps(meta, indent=2))


if __name__ == '__main__':
    main()
