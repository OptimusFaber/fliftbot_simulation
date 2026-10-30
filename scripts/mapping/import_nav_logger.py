#!/usr/bin/env python3
"""nav_* from a move logger → Gazebo/room_real drive_path.jsonl.

Tag-98 / nav frame: (0,0) at ceiling tag. Room/Gazebo (0,0) is the SW corner.

  gt_x = 11.685 + nav_y     # +X east
  gt_y =  3.525 - nav_x     # +Y north (windows)
  yaw_gt = nav_dgr − 90°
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

_MSK = timezone(timedelta(hours=3))


def timestamp(value: str) -> float:
    return datetime.strptime(value, '%Y_%m_%d_%H_%M_%S_%f').replace(
        tzinfo=_MSK).timestamp()


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def nav_to_room(nav_x: float, nav_y: float, nav_dgr: float) -> tuple[float, float, float]:
    yaw = math.radians(nav_dgr)
    return (
        CEILING_ORIGIN_X_M + nav_y,
        CEILING_ORIGIN_Y_M - nav_x,
        wrap(yaw - math.pi / 2.0),
    )


def pallet_docks() -> list[tuple[str, float, float, float]]:
    """Rear-pivot poses which put the middle of the forks in each tape box."""
    tine_mid_x = 0.37
    south_x = PALLET_ZONE_S['x'] + PALLET_ZONE_S['w'] / 2.0
    south_y = PALLET_ZONE_S['y'] + PALLET_ZONE_S['d'] / 2.0
    north_x = PALLET_ZONE_E['x'] + PALLET_ZONE_E['w'] / 2.0
    north_y = PALLET_ZONE_E['y'] + PALLET_ZONE_E['d'] / 2.0
    return [
        ('south', south_x, south_y - tine_mid_x, math.pi / 2.0),
        ('north', north_x, north_y + tine_mid_x, -math.pi / 2.0),
    ]


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument('--logger', type=Path, required=True)
    p.add_argument('--from-line', type=int, default=1)
    p.add_argument('--min-sep-m', type=float, default=0.05)
    p.add_argument(
        '--min-yaw-sep-deg', type=float, default=180.0,
        help='also keep stationary yaw samples (disabled by default)',
    )
    p.add_argument('--out', type=Path, required=True)
    args = p.parse_args()

    raw = []
    with args.logger.open(encoding='utf-8', newline='') as stream:
        header = stream.readline()
        if 'nav_x' not in header:
            raise SystemExit('logger has no nav_x column')
        keys = next(csv.reader([header]))
        for lineno, parts in enumerate(csv.reader(stream), start=2):
            if lineno < args.from_line:
                continue
            row = dict(zip(keys, parts))
            try:
                nav_t = row['nav_t']
                nav_x = float(row['nav_x'])
                nav_y = float(row['nav_y'])
                nav_dgr = float(row['nav_dgr'])
            except (KeyError, TypeError, ValueError):
                continue
            if nav_t.startswith('1970_'):
                continue
            if nav_dgr <= -0.999 and nav_x == 0.0 and nav_y == 0.0:
                continue
            t = timestamp(nav_t)
            key = (round(nav_x, 3), round(nav_y, 3), round(nav_dgr, 1))
            if raw and key == raw[-1][0]:
                continue
            gx, gy, gyaw = nav_to_room(nav_x, nav_y, nav_dgr)
            raw.append((key, t, gx, gy, gyaw, nav_x, nav_y, nav_dgr))

    if len(raw) < 2:
        raise SystemExit('not enough nav_* after --from-line')

    # A position-only decimator used to throw away turns made at (almost) the
    # same x/y.  That is especially destructive for this rear-pivot truck:
    # replay then sees the new heading only after it has already started the
    # next straight and makes a seemingly random 180 degree correction.
    spaced = [raw[0]]
    for rec in raw[1:]:
        prev = spaced[-1]
        moved = math.hypot(rec[2] - prev[2], rec[3] - prev[3])
        turned = abs(math.degrees(wrap(rec[4] - prev[4])))
        if moved >= args.min_sep_m or turned >= args.min_yaw_sep_deg:
            spaced.append(rec)
    if spaced[-1] is not raw[-1]:
        spaced.append(raw[-1])

    wps = []
    for i, rec in enumerate(spaced):
        _, t, x, y, yaw, nx, ny, nd = rec
        vx, wz = 0.0, 0.0
        if i + 1 < len(spaced):
            n = spaced[i + 1]
            dt = max(1e-3, n[1] - t)
            dx, dy = n[2] - x, n[3] - y
            c, s = math.cos(yaw), math.sin(yaw)
            vx = (c * dx + s * dy) / dt
            wz = wrap(n[4] - yaw) / dt
        direction = 0
        if i + 1 < len(spaced):
            # Spatial direction is more reliable than velocity magnitude:
            # nav poses can be separated by a long pause.
            longitudinal = math.cos(yaw) * dx + math.sin(yaw) * dy
            if math.hypot(dx, dy) >= 0.01:
                direction = 1 if longitudinal >= 0.0 else -1
        wps.append({
            't': round(t, 3),
            'x': round(x, 4),
            'y': round(y, 4),
            'yaw': round(yaw, 5),
            'vx': round(vx, 4),
            'wz': round(wz, 4),
            'direction': direction,
            'nav_x': nx,
            'nav_y': ny,
            'nav_dgr': nd,
        })

    # A reversal is the real insertion endpoint.  Only endpoints already near
    # a marked bay are adjusted: the rest of the trajectory remains nav-only.
    # This compensates for the fact that nav describes the rear pivot, while
    # the task is defined by where the forks land inside the yellow rectangle.
    snapped = []
    for i in range(len(wps) - 1):
        if not wps[i]['direction']:
            continue
        j = i + 1
        while j < len(wps) and not wps[j]['direction']:
            j += 1
        if j >= len(wps) or wps[j]['direction'] == wps[i]['direction']:
            continue
        # direction[i] describes the segment i -> i+1, therefore the actual
        # turnaround/insertion pose is i+1 (the common endpoint of both legs).
        endpoint = i + 1
        for dock_name, dock_x, dock_y, dock_yaw in pallet_docks():
            if math.hypot(
                    wps[endpoint]['x'] - dock_x,
                    wps[endpoint]['y'] - dock_y) < 0.35:
                wps[endpoint]['x'] = round(dock_x, 4)
                wps[endpoint]['y'] = round(dock_y, 4)
                wps[endpoint]['yaw'] = round(dock_yaw, 5)
                wps[endpoint]['dock'] = dock_name
                snapped.append(endpoint)
                break

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(''.join(json.dumps(w) + '\n' for w in wps), encoding='utf-8')
    length = sum(
        math.hypot(b['x'] - a['x'], b['y'] - a['y'])
        for a, b in zip(wps, wps[1:])
    )
    print(
        f'wrote {len(wps)} nav poses → {args.out}\n'
        f'  from_line={args.from_line} unique_in={len(raw)} length={length:.1f}m\n'
        f'  decimation: position={args.min_sep_m:.3f}m, '
        f'yaw={args.min_yaw_sep_deg:.1f}deg\n'
        f'  pallet insertion endpoints snapped: {len(snapped)}\n'
        f'  start room ({wps[0]["x"]:.3f},{wps[0]["y"]:.3f}) '
        f'yaw={math.degrees(wps[0]["yaw"]):.1f}°  '
        f'nav=({wps[0]["nav_x"]},{wps[0]["nav_y"]},{wps[0]["nav_dgr"]})\n'
        f'  tag98 (0,0) → room ({CEILING_ORIGIN_X_M},{CEILING_ORIGIN_Y_M})'
    )


if __name__ == '__main__':
    main()
