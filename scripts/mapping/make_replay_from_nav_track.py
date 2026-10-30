#!/usr/bin/env python3
"""Add wheel feed-forward to an existing, authoritative nav track.

Positions and headings are copied byte-for-value from the track JSONL.  The
logger line referenced by each pose supplies only enc_v/enc_dgr; encoder data
is never integrated into position.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

WHEELBASE_M = 1.410


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--track', type=Path, required=True)
    ap.add_argument('--logger', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()

    poses = [
        json.loads(line) for line in args.track.read_text().splitlines()
        if line.strip()
    ]
    wanted = {int(row['line']) for row in poses}
    feedback: dict[int, tuple[float, float]] = {}
    with args.logger.open(newline='') as stream:
        for lineno, row in enumerate(csv.DictReader(stream), start=2):
            if lineno not in wanted:
                continue
            try:
                feedback[lineno] = (float(row['enc_v']), float(row['enc_dgr']))
            except (KeyError, TypeError, ValueError):
                feedback[lineno] = (0.0, 0.0)

    missing = wanted - feedback.keys()
    if missing:
        raise SystemExit(f'{len(missing)} track lines are absent from logger')

    out = []
    for pose in poses:
        row = dict(pose)
        enc_v, enc_dgr = feedback[int(row['line'])]
        body_vx = -enc_v
        body_wz = body_vx * math.sin(math.radians(enc_dgr)) / WHEELBASE_M
        row.update({
            'vx': round(body_vx, 4),
            'wz': round(body_wz, 4),
            'enc_v': round(enc_v, 4),
            'enc_dgr': round(enc_dgr, 3),
        })
        out.append(row)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(
        ''.join(json.dumps(row) + '\n' for row in out), encoding='utf-8')
    print(f'wrote {len(out)} exact nav poses with wheel feed-forward -> {args.out}')


if __name__ == '__main__':
    main()
