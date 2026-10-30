#!/usr/bin/env python3
"""Render the requested two-tube DePHAN mounting concept."""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle


OUT = Path(__file__).resolve().parents[3] / "simulation/reference/dephan_mount_concept.png"


def label(ax, xy, text, *, dx=0.0, dy=0.0, color="#222"):
    ax.annotate(text, xy=xy, xytext=(xy[0] + dx, xy[1] + dy),
                fontsize=10, color=color,
                arrowprops=dict(arrowstyle="-", color=color, lw=1.0))


def main():
    fig, (side, top) = plt.subplots(1, 2, figsize=(15, 7), layout="constrained")
    pipe, bar, lidar, accent = "#3e4c53", "#66747a", "#f1f3f4", "#276fbf"

    # Side view: X horizontal, Z vertical. Both pipes start at the lidar.
    side.set_title("Вид сбоку XZ — требуемая схема")
    side.add_patch(Rectangle((1.29, 1.95), .16, .18, facecolor=lidar, edgecolor="#222", lw=2))
    side.add_patch(Circle((1.37, 2.04), .075, facecolor="#273842", edgecolor="#111", lw=2))
    side.text(1.37, 2.22, "DePHAN M360\n(1.37, 2.04)", ha="center", va="bottom", fontsize=10)

    # Tube 1: straight down from the lidar to crossbar A.
    side.plot([1.37, 1.37], [1.96, 1.42], color=pipe, lw=8, solid_capstyle="round")
    side.plot([1.10, 1.64], [1.42, 1.42], color=bar, lw=13, solid_capstyle="butt")
    side.plot(1.37, 1.42, "o", color=accent, ms=8)
    label(side, (1.37, 1.68), "1 — вертикальная труба\nот лидара вниз", dx=.14, dy=.04)
    label(side, (1.37, 1.42), "перекладина A\n(точка пересечения)", dx=.18, dy=-.12)

    # Tube 2: starts at lidar and runs diagonally to another crossbar.
    side.plot([1.31, .98], [1.98, 1.62], color=pipe, lw=8, solid_capstyle="round")
    side.plot([.68, 1.12], [1.62, 1.62], color=bar, lw=13, solid_capstyle="butt")
    side.plot(.98, 1.62, "o", color=accent, ms=8)
    label(side, (1.12, 1.77), "2 — боковая труба\nпод углом от лидара", dx=-.52, dy=.10)
    label(side, (.98, 1.62), "перекладина B\n(точка пересечения)", dx=-.23, dy=-.15)
    side.set(xlim=(.48, 1.82), ylim=(1.20, 2.42), xlabel="X, м", ylabel="Z, м")
    side.grid(alpha=.25)
    side.set_aspect("equal")

    # Top view confirms that tube 2 goes to the side (Y), not from tube 1.
    top.set_title("Вид сверху XY — боковая труба начинается у лидара")
    top.add_patch(Rectangle((1.20, .20), .34, .23, facecolor=lidar, edgecolor="#222", lw=2))
    top.add_patch(Circle((1.37, .315), .07, facecolor="#273842", edgecolor="#111", lw=2))
    top.text(1.37, .52, "DePHAN\n(1.37, +0.315)", ha="center", fontsize=10)
    top.plot([1.37, .98], [.315, .64], color=pipe, lw=8, solid_capstyle="round")
    top.plot([.76, 1.18], [.64, .64], color=bar, lw=13, solid_capstyle="butt")
    top.plot(.98, .64, "o", color=accent, ms=8)
    top.annotate("2 — боковая труба\nк перекладине B", xy=(1.17, .48), xytext=(.45, .78),
                 fontsize=10, arrowprops=dict(arrowstyle="-", color="#222", lw=1.0))
    top.scatter([1.37], [.315], s=50, color=accent, zorder=5)
    top.set(xlim=(.35, 1.8), ylim=(.0, 1.05), xlabel="X, м", ylabel="Y, м")
    top.grid(alpha=.25)
    top.set_aspect("equal")

    fig.suptitle("Крепление DePHAN: обе трубы выходят непосредственно из лидара", fontsize=15, fontweight="bold")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT, dpi=180)
    print(OUT)


if __name__ == "__main__":
    main()
