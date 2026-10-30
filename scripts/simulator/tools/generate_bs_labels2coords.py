#!/usr/bin/env python3
"""Export BS marker ground-truth in the legacy ``labels2coords.json`` format.

The navigation tools expect marker codes as keys and coordinates in centimetres:
``{"<code>": {"x": <cm>, "y": <cm>, "h": <cm>}}``.
Only physically placed (non-``extra``) tags are exported.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]
DEFAULT_ASSIGNMENT = ROOT / "simulation/config/bs_markers.yaml"
DEFAULT_OUTPUT = Path(os.environ.get("ROS_DATA_ROOT", ROOT.parent / "ros-data")) / "gt/bs/bs/labels2coords.json"


def height_cm(marker_label: str) -> int:
    """Return the physical mounting height for a BS marker."""
    if marker_label.startswith("dryer"):
        return 275
    if marker_label.startswith("cage"):
        return 370
    return 730


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assignment", type=Path, default=DEFAULT_ASSIGNMENT)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args()

    assignment = yaml.safe_load(args.assignment.read_text(encoding="utf-8"))["assignment"]
    labels = {
        str(item["code"]): {
            "x": item["x"],
            "y": item["y"],
            "h": round(float(item["height_m"]) * 100) if "height_m" in item else height_cm(item["marker_label"]),
        }
        for item in assignment
        if item["type"] == "normal"
    }
    if len(labels) != 155:
        raise ValueError(f"Expected 155 physical BS markers, got {len(labels)}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(labels, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {len(labels)} markers to {args.output}")


if __name__ == "__main__":
    main()
