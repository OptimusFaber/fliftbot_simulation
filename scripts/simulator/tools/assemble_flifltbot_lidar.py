#!/usr/bin/env python3
"""Assemble one optional upper-lidar configuration for the Gazebo robot."""

from __future__ import annotations

import argparse
import re
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "simulation" / "models" / "flifltbot"
DST = ROOT / "simulation" / "models" / ".runtime" / "flifltbot"

TOP_BEGIN = "<!-- LIDAR_TOP_BEGIN -->"
TOP_END = "<!-- LIDAR_TOP_END -->"
JOINT = re.compile(r'\n\s*<joint name="lidar_top_joint"[\s\S]*?</joint>')
PARTS = {
    "rplidar_old": ("<!-- RPLIDAR_OLD_PARTS_BEGIN", "<!-- RPLIDAR_OLD_PARTS_END -->"),
    "dephan_stick": ("<!-- DEPHAN_STICK_PARTS_BEGIN -->", "<!-- DEPHAN_STICK_PARTS_END -->"),
}
ALIASES = {
    "2d": "rplidar_old", "rplidar_old": "rplidar_old",
    "rplidar": "rplidar_box", "rplidar_box": "rplidar_box",
    "dephan": "dephan_stick", "dephan_stick": "dephan_stick", "m360": "dephan_stick",
    "none": "none", "no_top": "none", "no_upper": "none", "without": "none",
    "pandar": "pandar", "pandar40": "pandar", "pandar40p": "pandar",
}
SNIPPETS = {
    "rplidar_old": SRC / "lidar_top_2d.inc.sdf",
    "rplidar_box": SRC / "lidar_top_2d_box.inc.sdf",
    "pandar": SRC / "lidar_top_pandar.inc.sdf",
}


def _replace_block(text: str, begin: str, end: str, keep: bool) -> str:
    start = text.find(begin)
    stop = text.find(end, start + len(begin)) if start >= 0 else -1
    if start < 0 or stop < 0:
        raise SystemExit(f"missing assembly markers {begin!r} / {end!r} in model.sdf")
    stop += len(end)
    if keep:
        return text
    return text[:start] + text[stop:]


def _replace_top(text: str, profile: str, rate_hz: int) -> str:
    start = text.find(TOP_BEGIN)
    end = text.find(TOP_END, start + len(TOP_BEGIN)) if start >= 0 else -1
    if start < 0 or end < 0:
        raise SystemExit("missing LIDAR_TOP markers in model.sdf")
    end += len(TOP_END)

    if profile == "dephan_stick":
        block = text[start:end]
        block = block.replace("<update_rate>10</update_rate>",
                              f"<update_rate>{rate_hz}</update_rate>", 1)
    elif profile == "none":
        block = ""
    else:
        snippet_path = SNIPPETS[profile]
        block = snippet_path.read_text(encoding="utf-8")
        samples = 500 if profile in ("rplidar_old", "rplidar_box") and rate_hz == 10 else 1000
        replacements = {"__LIDAR_RATE__": str(rate_hz),
                        "__LIDAR_SAMPLES__": str(samples)}
        if profile == "pandar":
            replacements["__LIDAR_SAMPLES__"] = "900"
        for key, value in replacements.items():
            block = block.replace(key, value)
        block = TOP_BEGIN + "\n" + block.rstrip() + "\n    " + TOP_END

    assembled = text[:start] + block + text[end:]
    if profile == "none":
        assembled = JOINT.sub("", assembled)
    return assembled


def assemble(lidar: str, rate_hz: int = 10, output_dir: Path | None = None) -> Path:
    requested = lidar.lower().strip()
    if requested not in ALIASES:
        raise SystemExit("unknown upper configuration; choose none, dephan_stick, "
                         "rplidar, rplidar_old or pandar")
    profile = ALIASES[requested]
    if rate_hz not in (10, 20, 25):
        raise SystemExit(f"unsupported lidar rate {rate_hz}; expected 10, 20 or 25 Hz")
    if rate_hz == 25 and profile != "dephan_stick":
        raise SystemExit("25 Hz is supported only for the DePHAN stick configuration")

    text = (SRC / "model.sdf").read_text(encoding="utf-8")
    for name, (begin, end) in PARTS.items():
        text = _replace_block(text, begin, end,
                              keep=(name == "dephan_stick" and profile == "dephan_stick")
                              or (name == "rplidar_old" and profile in ("rplidar_old", "pandar")))
    text = _replace_top(text, profile, rate_hz)

    destination = Path(output_dir).resolve() if output_dir else DST
    destination.mkdir(parents=True, exist_ok=True)
    (destination / "model.sdf").write_text(text, encoding="utf-8")
    shutil.copy2(SRC / "model.config", destination / "model.config")
    return destination


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("lidar", choices=sorted(ALIASES))
    parser.add_argument("--rate", type=int, choices=(10, 20, 25), default=10)
    parser.add_argument("--output-dir", type=Path,
                        help="write model elsewhere; useful for previews without touching the live runtime model")
    args = parser.parse_args()
    profile = ALIASES[args.lidar]
    out = assemble(args.lidar, args.rate, args.output_dir)
    print(f"flifltbot upper configuration={profile} rate={args.rate}Hz → {out}")


if __name__ == "__main__":
    main()
