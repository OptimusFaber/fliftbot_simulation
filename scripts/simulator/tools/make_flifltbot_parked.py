#!/usr/bin/env python3
"""Build the parked simulation model without upper lidar assemblies."""
from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "simulation" / "models" / "flifltbot" / "model.sdf"
DST_DIR = ROOT / "simulation" / "models" / "flifltbot_parked"
DST = DST_DIR / "model.sdf"
CFG = DST_DIR / "model.config"


def strip_flifltbot(sdf: str) -> str:
    sdf = re.sub(
        r"\n\s*<!-- LIDAR_TOP_BEGIN -->.*?<!-- LIDAR_TOP_END -->\n",
        "\n",
        sdf,
        flags=re.S,
    )
    sdf = re.sub(
        r"\n\s*<!-- 3C:.*?<!-- 1C tiller",
        "\n      <!-- 1C tiller",
        sdf,
        flags=re.S,
    )
    sdf = re.sub(r"\s*<sensor\b[^>]*>.*?</sensor>", "", sdf, flags=re.S)
    sdf = re.sub(r"\s*<plugin\b[^>]*>.*?</plugin>", "", sdf, flags=re.S)
    sdf = re.sub(
        r"\n\s*<joint name=\"lidar_top_joint\"[\s\S]*?</joint>",
        "",
        sdf,
    )
    sdf = sdf.replace('<model name="flifltbot">', '<model name="flifltbot_parked">')
    sdf = sdf.replace("<static>false</static>", "<static>true</static>", 1)
    sdf = sdf.replace(
        "Up lidar 5:          x = +1.015, y = 0,     z = 1.645 (Ø5×3 on 5×5×2 stand)",
        "Parked prop: no 3C/3D camera box, no 3D hoop, no upper lidar, no sensors.",
    )
    return sdf


def main() -> None:
    text = strip_flifltbot(SRC.read_text(encoding="utf-8"))
    DST_DIR.mkdir(parents=True, exist_ok=True)
    DST.write_text(text, encoding="utf-8")
    CFG.write_text(
        """<?xml version="1.0"?>
<model>
  <name>flifltbot_parked</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>flifltbot</name></author>
  <description>
    Static handler_bot without 3C/3D upper frame or lidar_top.
    Same corpus, forks, tiller, 1A/2A, dock lidar housings (no sensors).
  </description>
</model>
""",
        encoding="utf-8",
    )
    assert "lidar_top" not in text
    assert "box3_collision" not in text
    assert "frame3_top" not in text
    assert "<sensor" not in text
    print(f"Wrote {DST}")


if __name__ == "__main__":
    main()
