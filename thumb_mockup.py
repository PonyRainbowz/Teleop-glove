"""
Thumb mock-up (rough, blocky on purpose): user's idea - two magnets along the thumb
metacarpal, read by two single-axis Hall sensors on a holder fixed to the hand.

Thumb chain (local coordinates: origin at the thumb MCP flexure, +Y toward the thumb tip,
+X toward the index finger, Z = 0 bed):
    T1  metacarpal holder: 2 CMC magnets (axis +X, facing TS) + MCP sensor
    =MCP flexure=  T2 (MCP magnet)  ~~bridge~~  T3 (IP sensor)  =IP flexure=  T4 (IP magnet)
    TS  hand-fixed holder with the 2 CMC sensors (branded face -X, toward the magnets),
        joined to the electronics box by a strip.  T1's base end is also tied to the box
        by a narrow strip near the CMC (where it moves least).
Run:  python thumb_mockup.py   -> out/step|stl/hand_with_thumb.*, out/preview/hand_with_thumb.png
"""
import math
import os

import cadquery as cq

import finger_part as fpm
from finger_part import (box, pocket, magnet_pocket, make_flexure, make_C, make_D, FG, TOP,
                         SP_W, SP_T, SP_TOP, MP_T, LEAD_SLOT_X, LEAD_SLOT_Y, GROOVE_W, GROOVE_D,
                         WALL2, CLR_MAGNET, MAGNET_D, MAGNET_L, Z_C, BRIDGE_T, CD_WIDTH)

# ---- thumb anatomy (median hand; ESTIMATES from memory, measure a real thumb) ----------
MC1_LEN = 46.0             # CMC centre -> MCP centre (first metacarpal)
PP_LEN = 34.0              # MCP -> IP as built (large hand; the bridge shortens it)
CMC_HAND = (-24.0, -62.0)  # CMC centre in hand coordinates (middle-finger f1 = origin)
THUMB_SPREAD = 40.0        # thumb axis vs the hand's Y axis, tip toward -X (deg)

# ---- CMC sensing (layout "A" of thumb_cmc_sim.py) ---------------------------------------
CMC_R = (14.0, 26.0)       # magnet distance from the CMC centre along the bone
CMC_GAP = 7.0              # magnet centre -> sensor centre
T1_START = 10.0            # T1 starts this far from the CMC centre
TS_W = 6.0                 # hand-side sensor holder width (X)
STRIP_W = 3.0              # T1 -> box tie strip


def side_magnet_pocket(cx, cy):
    """Magnet with its axis along X (disc in the Y-Z plane), round top, open at the bottom."""
    r = MAGNET_D / 2 + CLR_MAGNET
    wx = MAGNET_L + 2 * CLR_MAGNET
    p = box(cx - wx / 2, cx + wx / 2, cy - r, cy + r, -1.0, Z_C)
    cyl = cq.Solid.makeCylinder(r, wx, cq.Vector(cx - wx / 2, cy, Z_C), cq.Vector(1, 0, 0))
    return p.union(cq.Workplane("XY").add(cyl))


def make_thumb():
    w = CD_WIDTH
    y_cmc = -MC1_LEN
    # T1 = metacarpal block + the single-sensor MCP holder (make_C with L = 0)
    t1 = box(-w / 2, w / 2, y_cmc + T1_START, -FG - fpm.C_LEN + 0.3, 0, TOP)
    xm = w / 2 - 0.75 - (MAGNET_L / 2 + CLR_MAGNET)          # 0.75 wall toward TS
    for r in CMC_R:
        t1 = t1.cut(side_magnet_pocket(xm, y_cmc + r))
    t1 = t1.cut(fpm.mark("N", -0.5, y_cmc + CMC_R[0])).cut(fpm.mark("N", -0.5, y_cmc + CMC_R[1]))
    # wire groove for the MCP/IP sensor wires, kept beside the magnet pockets (0.45 wall)
    gx1 = xm - (MAGNET_L / 2 + CLR_MAGNET) - 0.45
    t1 = t1.cut(box(-w / 2 + WALL2, gx1, y_cmc, -FG - fpm.C_LEN + 1, TOP - GROOVE_D, TOP + 1))
    t1 = t1.union(make_C(dict(L=0.0)))
    t2 = make_D(dict(L=0.0))
    t3 = make_C(dict(L=PP_LEN))
    t4 = make_D(dict(L=PP_LEN))
    y0, y1 = FG + fpm.D_LEN, PP_LEN - FG - fpm.C_LEN
    bridge = box(-w / 2, w / 2, y0 - 0.3, y1 + 0.3, 0, BRIDGE_T)
    thumb = t1.union(make_flexure(0.0)).union(t2).union(bridge).union(t3)
    thumb = thumb.union(make_flexure(PP_LEN)).union(t4)
    # TS: hand-fixed holder, sensors facing -X at the magnet heights
    xs = xm + CMC_GAP
    ts = box(xs - SP_T / 2 - 0.75, xs - SP_T / 2 - 0.75 + TS_W,
             y_cmc + CMC_R[0] - 5, y_cmc + CMC_R[1] + 5, 0, TOP)
    for r in CMC_R:
        cy = y_cmc + r
        ts = ts.cut(pocket(xs, cy, SP_T, SP_W, SP_TOP))
        ts = ts.cut(box(xs - LEAD_SLOT_Y / 2, xs + LEAD_SLOT_Y / 2, cy - LEAD_SLOT_X / 2,
                        cy + LEAD_SLOT_X / 2, SP_TOP - 0.5, TOP + 1))
    return thumb, ts


def to_hand(shape):
    """Local thumb frame -> hand frame."""
    a = THUMB_SPREAD
    mcp = (CMC_HAND[0] - MC1_LEN * math.sin(math.radians(a)),
           CMC_HAND[1] + MC1_LEN * math.cos(math.radians(a)))
    return shape.rotate((0, 0, 0), (0, 0, 1), a).translate((mcp[0], mcp[1], 0))


def strip_to_box(shape_hand, box_x0, width, z=BRIDGE_T):
    """Flat strip from the +X side of a placed part straight to the box's left face."""
    bb = shape_hand.val().BoundingBox()
    yc = (bb.ymin + bb.ymax) / 2
    return box(bb.xmax - 3.0, box_x0 + 0.5, yc - width / 2, yc + width / 2, 0, z)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "out")
    hand, lay = fpm.make_hand()
    bx0 = lay["box"][0]
    thumb, ts = make_thumb()
    thumb_h, ts_h = to_hand(thumb), to_hand(ts)
    # tie strips: TS -> box (wide), T1 base -> box (narrow, near the CMC)
    t1_base = to_hand(box(-1, 1, -MC1_LEN + T1_START, -MC1_LEN + T1_START + 2, 0, 1))
    tie = strip_to_box(t1_base, bx0, STRIP_W)
    ts_strip = strip_to_box(ts_h, bx0, 10.0)
    full = hand.union(ts_h).union(ts_strip).union(thumb_h).union(tie)
    print("solids:", len(full.solids().vals()), fpm.bbox(full))
    fpm.export_part(full, "hand_with_thumb", out, "hand + thumb mock-up (CMC: 2 magnets + 2 sensors)")
    fpm.export_part(thumb.union(ts), "thumb_mockup", out, "thumb mock-up (local frame, TS separate)")


if __name__ == "__main__":
    main()
