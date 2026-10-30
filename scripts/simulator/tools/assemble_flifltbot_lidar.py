#!/usr/bin/env python3
"""Swap the simulated upper lidar in simulation/models/.runtime/flifltbot/."""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path

# scripts/simulator/tools/<file>.py -> repository root
ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "simulation" / "models" / "flifltbot"
DST = ROOT / "simulation" / "models" / ".runtime" / "flifltbot"
BEGIN = "<!-- LIDAR_TOP_BEGIN -->"
END = "<!-- LIDAR_TOP_END -->"
FRAME_BEGIN = "<!-- LIDAR_FRAME_BEGIN"
FRAME_END = "<!-- LIDAR_FRAME_END -->"
SNIPPETS = {
    "2d": SRC / "lidar_top_2d.inc.sdf",
    "dephan": SRC / "lidar_top_dephan.inc.sdf",
    "pandar": SRC / "lidar_top_pandar.inc.sdf",
}


def assemble(lidar: str, rate_hz: int = 10) -> Path:
    lidar = lidar.lower().strip()
    if lidar not in SNIPPETS:
        raise SystemExit(f"unknown lidar {lidar!r}; expected 2d, dephan or pandar")
    if rate_hz not in (10, 20, 25):
        raise SystemExit(f"unsupported lidar rate {rate_hz}; expected 10, 20 or 25 Hz")
    if lidar != "dephan" and rate_hz == 25:
        raise SystemExit("25 Hz is supported only by the DePHAN profile")
    snippet = SNIPPETS[lidar].read_text(encoding="utf-8")
    if lidar == "2d":
        replacements = {
            "__LIDAR_RATE__": str(rate_hz),
            "__LIDAR_SAMPLES__": str(500 if rate_hz == 10 else 1000),
        }
    elif lidar == "pandar":
        replacements = {
            "__LIDAR_RATE__": str(rate_hz),
            # Keep all 40 vertical channels, but cap the simulated horizontal
            # density at 0.4°.  Rendering 1800 azimuths against the detailed BS
            # world stalls the whole simulation at every scan; 900 preserves a
            # useful Pandar cloud while allowing real-time vehicle control.
            "__LIDAR_SAMPLES__": "900",
        }
    else:
        replacements = {"__LIDAR_RATE__": str(rate_hz)}
    for key, value in replacements.items():
        snippet = snippet.replace(key, value)
    snippet = snippet.rstrip() + "\n"
    src = (SRC / "model.sdf").read_text(encoding="utf-8")
    if lidar == "dephan":
        frame_start = src.find(FRAME_BEGIN)
        frame_end = src.find(FRAME_END)
        if frame_start < 0 or frame_end < 0 or frame_end <= frame_start:
            raise SystemExit(f"missing {FRAME_BEGIN} / {FRAME_END} in {SRC / 'model.sdf'}")
        src = src[:frame_start] + src[frame_end + len(FRAME_END):]
    i0 = src.find(BEGIN)
    i1 = src.find(END)
    if i0 < 0 or i1 < 0 or i1 <= i0:
        raise SystemExit(f"missing {BEGIN} / {END} in {SRC / 'model.sdf'}")
    i1 += len(END)
    assembled = src[:i0] + BEGIN + "\n" + snippet + "    " + END + src[i1:]
    DST.mkdir(parents=True, exist_ok=True)
    (DST / "model.sdf").write_text(assembled, encoding="utf-8")
    shutil.copy2(SRC / "model.config", DST / "model.config")
    return DST


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("lidar", choices=sorted(SNIPPETS))
    parser.add_argument("--rate", type=int, choices=(10, 20, 25), default=10)
    args = parser.parse_args()
    out = assemble(args.lidar, args.rate)
    print(f"flifltbot upper lidar={args.lidar} rate={args.rate}Hz → {out}", file=sys.stderr)


if __name__ == "__main__":
    main()
