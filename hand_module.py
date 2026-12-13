"""
Electronics module on the back of the hand (rigid: PLA / PETG / ABS).
Holds the 16-ch CD74HC4067 breakout and a Seeed XIAO nRF52840 Sense stacked above it.
Battery is NOT in the module (on the wrist strap, 2 wires).  Finger attachment (screws or
clamped between the halves) is left for later: this is a fit mock-up.

Module frame: X along the board (+ toward the little finger), Y toward the fingers, Z up.
Origin: X/Y centre of the module, Z = 0 at the inside floor.  The bottom is a saddle that
follows the back of the hand (from the hand model) + a glove gap.
"""
import cadquery as cq
import numpy as np

# ---- boards ---------------------------------------------------------------------------
MUX_L, MUX_W, MUX_T = 40.0, 18.0, 1.6   # estimated from the photo (16 x 2.54 pitch); MEASURE
MUX_HOLE_D = 3.0                        # mounting holes near the short ends (estimate)
MUX_UNDER = 1.0                         # solder joints under the board -> ledge height
MUX_TOP = 1.5                           # chip + wires on top
XIAO_L, XIAO_W = 21.0, 17.8             # Seeed datasheet: 21 x 17.8 mm (some list 17.5)
XIAO_H = 4.0                            # PCB + shield + USB-C, ESTIMATE - measure
STACK_GAP = 3.0                         # mux top surface -> XIAO PCB bottom (wires)
USB_W, USB_H = 9.5, 3.8                 # USB-C plug opening
# ---- shell ----------------------------------------------------------------------------
CLR = 0.5                               # board clearance per side
WALL = 1.6                              # 4 lines at 0.4
FLOOR = 1.2
LID = 1.2
GLOVE_GAP = 1.0                         # glove fabric between skin and module
SADDLE_MIN = 1.0                        # thinnest solid under the floor

IN_X = MUX_L + 2 * CLR
IN_Y = max(MUX_W, XIAO_W) + 2 * CLR
Z_MUX = MUX_UNDER                       # board bottom
Z_XIAO = Z_MUX + MUX_T + MUX_TOP + STACK_GAP - MUX_TOP   # XIAO PCB bottom
IN_Z = Z_XIAO + XIAO_H + 0.6
OUT_X, OUT_Y = IN_X + 2 * WALL, IN_Y + 2 * WALL


def board_dummies():
    mux = cq.Workplane("XY").box(MUX_L, MUX_W, MUX_T, centered=(True, True, False)).translate((0, 0, Z_MUX))
    for sx in (-1, 1):
        mux = mux.cut(cq.Workplane("XY").circle(MUX_HOLE_D / 2).extrude(5).translate((sx * (MUX_L / 2 - 2.5), 0, -1)))
    xiao = (cq.Workplane("XY").box(XIAO_L, XIAO_W, XIAO_H, centered=(True, True, False))
            .translate((IN_X / 2 - CLR - XIAO_L / 2, 0, Z_XIAO)))      # at the little-finger end
    return mux, xiao


def make_module(saddle):
    """saddle(x) -> bottom Z (module frame, below the floor, <= -FLOOR-SADDLE_MIN) along X.
    Returns dict(base, lid, mux, xiao)."""
    x0, x1 = -OUT_X / 2, OUT_X / 2
    xs = np.linspace(x0, x1, 41)
    zb = np.array([saddle(x) for x in xs])
    zb = np.minimum(zb, -FLOOR - SADDLE_MIN)
    pts = [(x0, IN_Z)] + [(float(x), float(z)) for x, z in zip(xs, zb)] + [(x1, IN_Z)]
    outer = (cq.Workplane("XZ").polyline(pts).close().extrude(-OUT_Y / 2, both=True))
    cav = cq.Workplane("XY").box(IN_X, IN_Y, IN_Z + 1, centered=(True, True, False))
    base = outer.cut(cav)
    # ledges for the mux under its short ends (solder clearance in the middle)
    for sx in (-1, 1):
        base = base.union(cq.Workplane("XY").box(4, IN_Y, MUX_UNDER, centered=(True, True, False))
                          .translate((sx * (IN_X / 2 - 2), 0, 0)))
    # openings: finger wires (front), thumb wires (thumb end), battery (back), USB-C (little end)
    zw = Z_MUX + MUX_T
    base = base.cut(cq.Workplane("XY").box(IN_X - 6, 2 * WALL + 1, 3.0, centered=(True, True, False))
                    .translate((0, OUT_Y / 2, zw)))                                   # front slot
    base = base.cut(cq.Workplane("XY").box(2 * WALL + 1, 8.0, 3.0, centered=(True, True, False))
                    .translate((-OUT_X / 2, 0, zw)))                                  # thumb side
    base = base.cut(cq.Workplane("XY").box(5.0, 2 * WALL + 1, 3.0, centered=(True, True, False))
                    .translate((-8.0, -OUT_Y / 2, zw)))                               # battery
    base = base.cut(cq.Workplane("XY").box(2 * WALL + 1, USB_W, USB_H, centered=(True, True, False))
                    .translate((OUT_X / 2, 0, Z_XIAO + 0.3)))                         # USB-C
    lid = (cq.Workplane("XY").box(OUT_X, OUT_Y, LID, centered=(True, True, False)).translate((0, 0, IN_Z))
           .edges("|Z").fillet(1.5).faces(">Z").edges().fillet(0.8))
    mux, xiao = board_dummies()
    return dict(base=base, lid=lid, mux=mux, xiao=xiao)


if __name__ == "__main__":
    m = make_module(lambda x: -FLOOR - SADDLE_MIN - 0.002 * x * x)
    print("outer", round(OUT_X, 1), round(OUT_Y, 1), "inside height", round(IN_Z, 1),
          "valid", m["base"].val().isValid())
