#!/usr/bin/env python3
"""Compress a dense nav polyline into src-style follow_track actions.

Dense samples self-overlap in the aisle; snapping to the nearest point
jumps to a later pass. Actions are long straight legs plus corners and
the GT pallet-tape docks from the global room map.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))

from fliftbot_sim.support.real_room_gt import PALLET_ZONE_E, PALLET_ZONE_S


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def zone_center(z: dict) -> tuple[float, float]:
    return z['x'] + z['w'] / 2.0, z['y'] + z['d'] / 2.0


def docks() -> list[dict]:
    tine = 0.37
    sx, sy = zone_center(PALLET_ZONE_S)
    nx, ny = zone_center(PALLET_ZONE_E)
    return [
        {
            'name': 'south_tape',
            'x': sx,
            'y': sy - tine,
            'yaw': math.pi / 2.0,
            'tape': (sx, sy),
        },
        {
            'name': 'north_tape',
            'x': nx,
            'y': ny + tine,
            'yaw': -math.pi / 2.0,
            'tape': (nx, ny),
        },
    ]


def heading(a: dict, b: dict) -> float:
    return math.atan2(b['y'] - a['y'], b['x'] - a['x'])


def dist(a: dict, b: dict) -> float:
    return math.hypot(b['x'] - a['x'], b['y'] - a['y'])


def simplify(wps: list[dict], min_sep=0.70, corner_deg=32.0, max_sep=2.4) -> list[int]:
    n = len(wps)
    idx = [0]
    last = 0
    for i in range(1, n - 1):
        d = dist(wps[last], wps[i])
        turn = abs(math.degrees(wrap(
            heading(wps[i], wps[i + 1]) - heading(wps[last], wps[i]))))
        if d >= max_sep or (d >= min_sep and turn >= corner_deg):
            idx.append(i)
            last = i
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return idx


def snap_docks(nodes: list[dict], radius=0.85) -> None:
    for dock in docks():
        best_i = min(
            range(len(nodes)),
            key=lambda i: math.hypot(nodes[i]['x'] - dock['x'], nodes[i]['y'] - dock['y']),
        )
        if math.hypot(nodes[best_i]['x'] - dock['x'], nodes[best_i]['y'] - dock['y']) <= radius:
            nodes[best_i]['x'] = dock['x']
            nodes[best_i]['y'] = dock['y']
            nodes[best_i]['yaw'] = dock['yaw']
            nodes[best_i]['dock'] = dock['name']


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument('--path', type=Path, required=True, help='dense drive_path.jsonl')
    p.add_argument('--out', type=Path, default=None)
    args = p.parse_args()
    wps = [
        json.loads(line)
        for line in args.path.read_text(encoding='utf-8').splitlines()
        if line.strip()
    ]
    if len(wps) < 2:
        raise SystemExit('need ≥2 path samples')
    idx = simplify(wps)
    nodes = []
    for i, k in enumerate(idx):
        row = dict(wps[k])
        row['src_i'] = k
        row['vertex'] = i
        nodes.append(row)
    snap_docks(nodes)
    actions = []
    for i in range(len(nodes) - 1):
        a, b = nodes[i], nodes[i + 1]
        nxt = nodes[i + 2] if i + 2 < len(nodes) else b
        turn = abs(math.degrees(wrap(heading(b, nxt) - heading(a, b)))) if i + 2 < len(nodes) else 0.0
        actions.append({
            'op': 'follow_track',
            'i': i,
            'x0': round(a['x'], 4),
            'y0': round(a['y'], 4),
            'yaw0': round(a['yaw'], 5),
            'x1': round(b['x'], 4),
            'y1': round(b['y'], 4),
            'yaw1': round(b['yaw'], 5),
            'x2': round(nxt['x'], 4),
            'y2': round(nxt['y'], 4),
            'len_m': round(dist(a, b), 3),
            'next_turn_deg': round(turn, 1),
            'dock': a.get('dock') or b.get('dock'),
        })
    actions = [a for a in actions if a['len_m'] >= 0.15]
    for i, a in enumerate(actions):
        a['i'] = i
        if i + 1 < len(actions):
            a['x2'] = actions[i + 1]['x1']
            a['y2'] = actions[i + 1]['y1']
            a['next_turn_deg'] = round(abs(math.degrees(wrap(
                math.atan2(a['y2'] - a['y1'], a['x2'] - a['x1'])
                - math.atan2(a['y1'] - a['y0'], a['x1'] - a['x0'])
            ))), 1)
        else:
            a['x2'], a['y2'] = a['x1'], a['y1']
            a['next_turn_deg'] = 0.0
    out = args.out or args.path.with_name('drive_actions.jsonl')
    out.write_text(''.join(json.dumps(a) + '\n' for a in actions), encoding='utf-8')
    print(f'wrote {len(actions)} follow_track legs → {out}')
    for a in actions:
        tag = f" dock={a['dock']}" if a.get('dock') else ''
        print(
            f"  {a['i']:02d} ({a['x0']:.2f},{a['y0']:.2f}) → "
            f"({a['x1']:.2f},{a['y1']:.2f}) {a['len_m']:.2f}m "
            f"turn {a['next_turn_deg']:.0f}°{tag}"
        )


if __name__ == '__main__':
    main()
