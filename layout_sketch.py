"""Plan-view sketch (not CAD) of the 'box on the wrist' architecture.  Right hand, back
of the hand up, origin = middle-finger f1; dimensions from the hand layout in
finger_part.py, the rest are rough placeholders.  Run: python layout_sketch.py"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, FancyBboxPatch

import finger_part as fpm

WRIST_Y = -85.0            # wrist crease (placeholder)
CMC = (-24.0, -62.0)
THUMB_SPREAD, MC1, PP = 40.0, 46.0, 34.0


def bar(ax, p0, ang, y0, y1, w, **kw):
    """Rectangle along an axis through p0 at angle ang (deg, tip toward -X), local y0..y1."""
    a = math.radians(ang)
    u = (-math.sin(a), math.cos(a)); n = (math.cos(a), math.sin(a))
    pts = [(p0[0] + u[0] * y + n[0] * x, p0[1] + u[1] * y + n[1] * x)
           for y, x in ((y0, -w / 2), (y1, -w / 2), (y1, w / 2), (y0, w / 2))]
    ax.add_patch(Polygon([(q[1], q[0]) for q in pts], closed=True, **kw))


def main():
    fig, ax = plt.subplots(figsize=(13, 8))
    lay = fpm.hand_layout()
    sty_f = dict(fc="#4a90d9", ec="k", lw=0.6)
    for n, p in lay["fingers"].items():
        L = fpm.FINGERS[n]["L_big"]
        bar(ax, (p["x"], p["y"]), -p["spread"], -fpm.A_BACK, L + 9.0, fpm.A_WIDTH, **sty_f)
        ax.text(p["y"] + L / 2, p["x"] + 7, f"{n}\n(separate print)", fontsize=7, ha="center")
    # hand plate (rigid, PETG or thick TPU)
    plate = [(-30, -20), (38, -26), (38, -80), (-28, -80), (-34, -68)]
    ax.add_patch(Polygon([(y, x) for x, y in plate], closed=True, fc="#f2c14e", ec="k", lw=0.8, alpha=0.8))
    ax.text(-50, 5, "hand plate\n(rigid, strapped\naround the palm)", fontsize=8, ha="center")
    # thumb, finger-style: A on the plate, B on the metacarpal, MCP and IP pairs
    a = math.radians(THUMB_SPREAD)
    bar(ax, CMC, THUMB_SPREAD, -11, -0.75, 10.75, fc="#e07a5f", ec="k", lw=0.6)
    bar(ax, CMC, THUMB_SPREAD, 0.75, MC1 + PP + 9, 7.0, **sty_f)
    ax.text(CMC[1] + 18, CMC[0] - 30, "thumb part (separate print)\nA on plate =CMC= B ~ MCP pair ~ IP pair",
            fontsize=8)
    # wrist: A (sensors) on the box side, B (magnets) on the plate, flexure + stretchy bridge
    ax.add_patch(Rectangle((WRIST_Y - 6, -6), 5, 12, fc="#e07a5f", ec="k"))
    ax.add_patch(Rectangle((WRIST_Y + 1, -6), 5, 12, fc="#4a90d9", ec="k"))
    ax.text(WRIST_Y, 9, "wrist pair\n(2 sensors + 2 magnets)", fontsize=7, ha="center")
    ax.axvline(WRIST_Y, color="grey", ls="--", lw=0.8)
    ax.text(WRIST_Y + 1, -42, "wrist crease", fontsize=7, color="grey", rotation=90)
    # box on a wrist strap
    ax.add_patch(FancyBboxPatch((WRIST_Y - 52, -22), 40, 44, boxstyle="round,pad=1",
                                fc="#9aa5b1", ec="k"))
    ax.add_patch(Rectangle((WRIST_Y - 58, -40), 54, 80, fc="none", ec="k", ls=":", lw=1))
    ax.text(WRIST_Y - 32, 0, "electronics box\non wrist strap", fontsize=8, ha="center", va="center")
    ax.set_xlim(-150, 100); ax.set_ylim(-95, 50); ax.set_aspect("equal")
    ax.invert_yaxis()
    ax.set_xlabel("Y (mm, toward fingertips)"); ax.set_ylabel("X (mm, + = little-finger side)")
    ax.set_title("Layout sketch: box on the wrist, rigid hand plate, separate finger and thumb prints\n"
                 "red = sensor holder fixed to the reference, blue = moving parts, yellow = hand plate")
    ax.grid(lw=0.3, alpha=0.5)
    here = os.path.dirname(os.path.abspath(__file__))
    fig.tight_layout(); fig.savefig(os.path.join(here, "out", "preview", "layout_wrist_box.png"), dpi=130)


if __name__ == "__main__":
    main()
