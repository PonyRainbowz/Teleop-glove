"""
Hall-sensor data glove - one finger part (TPU, printed flat, no supports).

Parametric CadQuery model.  Run:   python finger_part.py
Outputs (next to this file):  out/step/*.step, out/stl/*.stl, out/preview/*.png|svg,
                              out/clearance.json, report.md

Coordinates (every finger part):
    X across the hand (+ toward the little finger), Y along the finger (+ toward the tip),
    Z up, away from the skin.  Z = 0 is the bottom / print-bed face.
    Origin: X = Y = 0 at the centre of flexure f1; Z = 0 on the bottom face
    (the f1 mid-plane is at Z = FLEX_T/2 = 0.4).  Every finger shares Z = 0, so the
    four parts can later be placed side by side with a pure X/Y translation.

Chain along +Y:   A (base sensors) =f1= B (base magnets) ~~bridge~~ C (mid sensor) =f2= D (mid magnet)
All lengths in mm, angles in degrees.
"""
import math
import os
import json

import cadquery as cq

# =====================================================================================
# PARAMETERS
# =====================================================================================

# ---- components (nominal - measure with calipers) ----------------------------------
SENSOR_W = 4.0             # OH49E TO-92S body width  (X)
SENSOR_H = 3.0             # body height (Z), leads point +Z (sensor mounted upside down)
SENSOR_T = 1.5             # body thickness (Y), branded face toward the magnet
SENSOR_LEAD_D = 0.43       # lead size (info only, slot is sized below)
SENSOR_LEAD_PITCH = 1.27   # (info only)
HALL_ELEMENT_OFFSET = 0.0  # element position from body centre, + = toward branded face (Y)
LEAD_Y_OFFSET = 0.0        # lead row position from body centre in Y (assumed centred)
MAGNET_D = 3.0             # disc magnet diameter (lies in the X-Z plane)
MAGNET_L = 2.0             # disc thickness, axis along Y (axially magnetised)

# ---- critical sensing geometry (from magnetic simulation - do not change) ---------
FLEX_LEN = 1.5             # flexure length along Y (f1 and f2)
FLEX_T = 0.8               # flexure thickness (Z), 4 layers at 0.2
FLEX_W = 3.0               # flexure width (X)
SENS_A = 2.5               # sensor (Hall element) centre behind flexure centre
MAG_B = 2.6                # magnet centre past flexure centre
H_ABOVE = 2.0              # element / magnet centre above flexure mid-plane
SEP = 4.75                 # base-knuckle sensor spacing (X = +-SEP/2)
MAG_SEP = 4.75             # base-knuckle magnet spacing

# ---- fits / printing ----------------------------------------------------------------
CLR_MAGNET = 0.10          # per side
CLR_SENSOR = 0.15          # per side
POCKET_CHAMFER = 0.2       # entrance chamfer (one layer)
LEAD_SLOT_X = 3.8          # lead slot through the pocket ceiling
LEAD_SLOT_Y = 0.8
GROOVE_W = 4.5             # wire groove on top, behind each sensor
GROOVE_D = 1.0
ROOF_T = 0.8               # material above the highest pocket ceiling
WALL1 = 0.45               # single extrusion line
WALL2 = 0.85               # two lines
TOP_EDGE_CHAMFER = 0.4     # on the top edges facing a hinge gap (hyper-extension)
MARK_DEPTH = 0.3           # polarity letters, engraved into the bottom face
MARK_SIZE = 2.4            # letter height
VELCRO = 8.0               # min square velcro pad on the bottom of A, B, C, D

# ---- holder sizes -------------------------------------------------------------------
A_BACK = 11.0              # A extends to Y = -A_BACK  (limit 14)
B_LEN_MIN = 8.0            # B length along Y (>= velcro pad; spec asked ~7)
C_LEN = 8.0                # C length along Y
D_LEN = 8.25               # D length along Y   (D ends at f2 + FLEX_LEN/2 + D_LEN <= 11)
CD_WIDTH = 6.0             # C and D width: sensor pocket + two 0.85 walls (limit 10)

# ---- shaping (less blocky) ----------------------------------------------------------
# Height profile along Y: full height over the pockets, then a smooth S-curve (horizontal
# tangent at both ends) down toward the ends of the part and into the bridge.
TAPER_MARGIN = WALL2       # flat top continues this far past the last pocket before tapering
BRIDGE_BLEND = 3.0         # the taper runs this far onto the bridge (blends into the strip)
# A's back end now tapers into a flat strip (like B into the bridge) that runs to the
# electronics box; a stand-alone finger part ends part way down that taper.
D_END_Z = 1.6              # height of D's tip end
ROUND_AB = 1.5             # radius of the rounded top long edges of A and B (cross-section)
ROUND_CD = 0.8             # same for C and D (narrower, keeps the groove walls)
PLAN_R = 2.0               # rounded plan corners at A's back end and D's tip

# ---- bridge (B -> C) ----------------------------------------------------------------
BRIDGE_T = 0.8             # flat strip on the bed, Z = 0 .. BRIDGE_T
# flat strip, width B_WIDTH at the B end tapering linearly to CD_WIDTH at the C end

# ---- hinge checks -------------------------------------------------------------------
MIN_CLEARANCE = 0.3
FLEX_RANGE = 100.0         # fingertip down
HYPER_RANGE = 15.0         # fingertip up

# ---- per finger ---------------------------------------------------------------------
#   L_big    : f1 -> f2 knuckle-top distance at rest, 95th-pct male proximal phalanx
#   L_small  : same, 5th-pct female
#   reserve  : extra bridge length for bending.  The knuckle tops move apart when the
#              finger bends (hand_fit.py, report section 10): in a fist (MCP 90, PIP 100)
#              f1 -> f2 grows by 15.3 / 20.7 / 18.9 / 20.6 mm (little / middle / ring /
#              index) on the median test hand; scaled up to the 95th-pct finger and rounded up.
#   L        : as built = L_big + reserve.  The flat bridge is printed this long and arches
#              up on the finger; it flattens as the finger bends.
#   splay    : +- splay range at the base knuckle
#   trim_A/B : angle of the radial cut on the outer corners of A / B facing f1.
#              Splay about the f1 centre is clean if trim_A + trim_B > splay.
FINGERS = {
#   splay ±15 (30 deg total): normal active MCP abduction is about 20-30 deg
#   (goniometry norms, e.g. Physiotutors / Physiopedia), so ±15 about the rest pose.
    "index":  dict(L_big=51.0, L_small=38.5, reserve=23.0, splay=15.0, trim_A=11.0, trim_B=11.0),
    "middle": dict(L_big=55.5, L_small=41.5, reserve=25.0, splay=15.0, trim_A=11.0, trim_B=11.0),
    "ring":   dict(L_big=50.0, L_small=38.0, reserve=22.0, splay=15.0, trim_A=11.0, trim_B=11.0),
    "little": dict(L_big=41.5, L_small=31.5, reserve=19.0, splay=15.0, trim_A=11.0, trim_B=11.0),
}
for _f in FINGERS.values():
    _f["L"] = _f["L_big"] + _f["reserve"]

# ---- hand layout (one-piece print) --------------------------------------------------
# Position of each finger's f1 centre (over the MCP knuckle) in hand coordinates, origin at
# the middle-finger f1.  Median hand = mean of the 50th-percentile man and woman.
#   Hand breadth at the metacarpals: men 87, women 76  -> 81.5 mm (Pheasant, "Bodyspace",
#   quoted from memory, NOT checked).  Knuckle centre spacing and the step-back of the
#   knuckle line are ESTIMATES scaled to that breadth - measure a real hand.
HAND_MCP = {               # finger: (X, Y)
    "index":  (-19.5, -4.0),
    "middle": (0.0, 0.0),
    "ring":   (18.0, -4.0),
    "little": (34.5, -13.0),
}
# Rest-pose fan (deg, + = fingertip toward the little-finger side), relative to the middle
# finger.  Measured on a photo of a relaxed hand (back of the hand, flat on a table):
# finger axes from the photo vertical, toward the thumb: index 5.3, middle 1.2, ring 0.8,
# little 0.6 deg -> angles between neighbours 4.1, 0.4, 0.2 deg, average 1.6 deg.
# Used as an even step between neighbouring fingers.  Hand-drawn centrelines on one
# photo with some camera perspective: about +-1 deg.
REST_STEP = 1.6
FINGER_SPREAD = {"index": -REST_STEP, "middle": 0.0, "ring": REST_STEP, "little": 2 * REST_STEP}

# ---- electronics box (mock-up cuboid; microcontroller + 16-ch mux + LiPo) -------------
BOX_W = 0.0                # X; 0 = just wide enough to take all four finger strips
BOX_L = 40.0               # Y
BOX_H = 12.0               # Z
CONN_W = 6.0               # finger-to-box strip: A width at A, tapering to this at the box
BOX_GAP = 10.0             # min strip length between the rearmost A and the box
# box X centre = middle of the outer finger centres; box front = rearmost A back - BOX_GAP

# =====================================================================================
# DERIVED
# =====================================================================================
FG = FLEX_LEN / 2.0                         # half hinge gap
Z_MID = FLEX_T / 2.0                        # flexure mid-plane
Z_C = Z_MID + H_ABOVE                       # element / magnet centre height (2.4)
SP_W = SENSOR_W + 2 * CLR_SENSOR            # sensor pocket 4.3
SP_T = SENSOR_T + 2 * CLR_SENSOR            # 1.8
SP_TOP = Z_C + SENSOR_H / 2 + CLR_SENSOR    # sensor pocket ceiling 4.05
MP_W = MAGNET_D + 2 * CLR_MAGNET            # magnet pocket 3.2 (X)
MP_T = MAGNET_L + 2 * CLR_MAGNET            # 2.2 (Y)
MP_TOP = Z_C + MAGNET_D / 2 + CLR_MAGNET    # 4.0 (top of the round ceiling)
TOP = max(SP_TOP, MP_TOP) + ROOF_T          # 4.85
A_WIDTH = SEP + SP_W + 2 * WALL2            # 10.75
B_WIDTH = MAG_SEP + MP_W + 2 * WALL2        # 9.65
BIG = 100.0


# =====================================================================================
# helpers
# =====================================================================================
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def pocket(cx, cy, wx, wy, z_top, chamfer=POCKET_CHAMFER):
    """Pocket open at Z=0, with an entrance chamfer."""
    p = box(cx - wx / 2, cx + wx / 2, cy - wy / 2, cy + wy / 2, -1.0, z_top)
    if chamfer > 0:
        c = (cq.Workplane("XY").center(cx, cy).rect(wx + 2 * chamfer, wy + 2 * chamfer)
             .extrude(chamfer, taper=45))
        p = p.union(c)
    return p


def magnet_pocket(cx, cy, clr=CLR_MAGNET, chamfer=POCKET_CHAMFER):
    """Pocket open at Z=0 whose ceiling is a half-cylinder (axis along Y) matching the
    disc: a vertical slot up to the magnet centre, then a round top."""
    r = MAGNET_D / 2 + clr
    wy = MAGNET_L + 2 * clr
    p = box(cx - r, cx + r, cy - wy / 2, cy + wy / 2, -1.0, Z_C)
    cyl = cq.Solid.makeCylinder(r, wy, cq.Vector(cx, cy - wy / 2, Z_C), cq.Vector(0, 1, 0))
    p = p.union(cq.Workplane("XY").add(cyl))
    if chamfer > 0:
        c = (cq.Workplane("XY").center(cx, cy).rect(2 * r + 2 * chamfer, wy + 2 * chamfer)
             .extrude(chamfer, taper=45))
        p = p.union(c)
    return p


def yz_prism(pts, x_half):
    """Polygon given in (Y, Z), extruded symmetric along X."""
    return cq.Workplane("YZ").polyline(pts).close().extrude(x_half, both=True)


def mark(txt, cx, cy):
    """Letter engraved into the bottom face, readable when looking at the bottom."""
    t = cq.Workplane("XY").text(txt, MARK_SIZE, MARK_DEPTH + 0.5, halign="center",
                                valign="center", font="DejaVu Sans", kind="bold")
    t = t.translate((0, 0, -0.5)).mirror("YZ")
    return t.translate((cx, cy, 0))


def sensor_body_y(element_y, toward_magnet):
    """Body centre so that the Hall element lands at element_y."""
    return element_y - toward_magnet * HALL_ELEMENT_OFFSET


def top_chamfer_wedge(face_y, direction, c=TOP_EDGE_CHAMFER):
    """Wedge removing the top edge of a face at Y=face_y.  direction=+1: material is at
    Y < face_y (face looks +Y);  -1: material at Y > face_y."""
    d = direction
    # triangle whose 45-deg hypotenuse runs from (face_y - d c, TOP) through (face_y, TOP - c)
    pts = [(face_y - d * c, TOP + 0.01), (face_y + d * 2.0, TOP + 0.01),
           (face_y + d * 2.0, TOP - c - 2.0)]
    return yz_prism(pts, BIG / 2)


def radial_trim_poly(face_y, sign, alpha, half_w):
    """Plan polygon (XY) to cut away the outer corners of a holder that faces f1.
    Kept material: |y| >= max(|face_y|, |x| tan(alpha)) on the holder's side.
    sign = -1 for A (holder at -Y), +1 for B."""
    t = math.tan(math.radians(alpha))
    xk = abs(face_y) / t
    xe = half_w + 2.0
    pts = [(-xe, sign * xe * t), (-xk, sign * abs(face_y)), (xk, sign * abs(face_y)),
           (xe, sign * xe * t), (xe, -sign * 3.0), (-xe, -sign * 3.0)]
    return cq.Workplane("XY").polyline(pts).close().extrude(BIG).translate((0, 0, -BIG / 2))


# =====================================================================================
# holders
# =====================================================================================
def make_A(fp, marks=True):
    w = A_WIDTH
    a = box(-w / 2, w / 2, -A_BACK, -FG, 0, TOP)
    if not fp.get("conn_len"):          # free back end: round the plan corners
        a = a.edges("|Z and <Y").fillet(PLAN_R)
    a = a.cut(radial_trim_poly(-FG, -1, fp["trim_A"], w / 2))
    a = a.cut(top_chamfer_wedge(-FG, +1))
    by = sensor_body_y(-SENS_A, +1)
    g_y0 = by - SP_T / 2 - WALL1            # groove starts behind the pocket back wall
    for sx in (-SEP / 2, SEP / 2):
        a = a.cut(pocket(sx, by, SP_W, SP_T, SP_TOP))
        a = a.cut(box(sx - LEAD_SLOT_X / 2, sx + LEAD_SLOT_X / 2,
                      by + LEAD_Y_OFFSET - LEAD_SLOT_Y / 2, by + LEAD_Y_OFFSET + LEAD_SLOT_Y / 2,
                      SP_TOP - 0.5, TOP + 1))
        a = a.cut(box(sx - GROOVE_W / 2, sx + GROOVE_W / 2, -A_BACK - 1, g_y0,
                      TOP - GROOVE_D, TOP + 1))
    return a


def b_front(fp):
    t = math.tan(math.radians(fp["trim_B"]))
    return max(FG + B_LEN_MIN, VELCRO / 2 * t + VELCRO)


def make_B(fp, marks=True):
    w = B_WIDTH
    yf = b_front(fp)
    b = box(-w / 2, w / 2, FG, yf, 0, TOP)
    b = b.cut(radial_trim_poly(FG, +1, fp["trim_B"], w / 2))
    b = b.cut(top_chamfer_wedge(FG, -1))
    for mx in (-MAG_SEP / 2, MAG_SEP / 2):
        b = b.cut(magnet_pocket(mx, MAG_B))
    if marks:
        my = MAG_B + MP_T / 2 + 0.7 + MARK_SIZE / 2
        b = b.cut(mark("N", -MAG_SEP / 2, my))     # -X magnet: N faces its sensor
        b = b.cut(mark("S", +MAG_SEP / 2, my))     # +X magnet: S faces its sensor
    return b


def make_C(fp, marks=True):
    L = fp["L"]
    w = CD_WIDTH
    y1 = L - FG
    c = box(-w / 2, w / 2, y1 - C_LEN, y1, 0, TOP)
    c = c.cut(top_chamfer_wedge(y1, +1))
    by = sensor_body_y(L - SENS_A, +1)
    c = c.cut(pocket(0, by, SP_W, SP_T, SP_TOP))
    c = c.cut(box(-LEAD_SLOT_X / 2, LEAD_SLOT_X / 2, by + LEAD_Y_OFFSET - LEAD_SLOT_Y / 2,
                  by + LEAD_Y_OFFSET + LEAD_SLOT_Y / 2, SP_TOP - 0.5, TOP + 1))
    g_y0 = by - SP_T / 2 - WALL1
    c = c.cut(box(-GROOVE_W / 2, GROOVE_W / 2, y1 - C_LEN - 1, g_y0, TOP - GROOVE_D, TOP + 1))
    return c


def make_D(fp, marks=True):
    L = fp["L"]
    w = CD_WIDTH
    y0 = L + FG
    d = box(-w / 2, w / 2, y0, y0 + D_LEN, 0, TOP).edges("|Z and >Y").fillet(PLAN_R)
    d = d.cut(top_chamfer_wedge(y0, -1))
    d = d.cut(magnet_pocket(0, L + MAG_B))
    if marks:
        d = d.cut(mark("N", 0, L + MAG_B + MP_T / 2 + 0.7 + MARK_SIZE / 2))
    return d


def make_flexure(yc, trims=None):
    """Circular-notch flexure (plan view): the gaps beside the flexure end in a half
    circle of radius FLEX_LEN/2, tangent to both holder faces.  The flexure is FLEX_W
    wide at its centre line (the bending point) and widens smoothly to
    FLEX_W + FLEX_LEN at the roots, so there are no sharp inside corners."""
    r = FG
    xo = FLEX_W / 2 + r
    f = box(-xo, xo, yc - FG - 0.3, yc + FG + 0.3, 0, FLEX_T)
    for sx in (-xo, xo):
        f = f.cut(cq.Workplane("XY").center(sx, yc).circle(r).extrude(FLEX_T + 2).translate((0, 0, -1)))
    if trims:   # f1 only: where a splay cut starts inside the notch, follow the holder face
        for alpha, sg in ((trims[0], -1), (trims[1], +1)):
            t = math.tan(math.radians(alpha))
            xk, xe = FG / t, xo + 1.0
            if xk >= xo:
                continue
            for sx in (-1, 1):
                tri = [(sx * xk, yc + sg * FG), (sx * xe, yc + sg * FG), (sx * xe, yc + sg * xe * t)]
                f = f.cut(cq.Workplane("XY").polyline(tri).close().extrude(FLEX_T + 2).translate((0, 0, -1)))
    return f


def make_bridge(y0, y1, height=BRIDGE_T):
    """Flat TPU strip on the bed (Z = 0 .. BRIDGE_T), as wide as B at its B end and as
    wide as C at its C end.  It bows up when B and C are pushed together.
    Built `height` tall and then cut by the height envelope, which leaves the strip
    BRIDGE_T thick with smooth blends up into B and C."""
    ya, yb = y0 - 0.3, y1 + 0.3            # 0.3 overlap into the holders
    wa, wb = B_WIDTH / 2, CD_WIDTH / 2
    pts = [(-wa, ya), (wa, ya), (wb, yb), (-wb, yb)]
    return cq.Workplane("XY").polyline(pts).close().extrude(height)


def _scurve(y, y_lo, z_lo, y_hi, z_hi):
    s = min(max((y - y_lo) / (y_hi - y_lo), 0.0), 1.0)
    return z_lo + (z_hi - z_lo) * (1 - math.cos(math.pi * s)) / 2


def height_profile(fp, back_ext=0.0):
    """z_max(y) for the whole finger: list of (y, z) points."""
    L = fp["L"]
    yb1, yc0 = b_front(fp), L - FG - C_LEN
    a_flat = -(SENS_A + SP_T / 2) - TAPER_MARGIN
    b_flat = MAG_B + MP_T / 2 + TAPER_MARGIN
    c_flat = L - SENS_A - SP_T / 2 - TAPER_MARGIN
    d_flat = L + MAG_B + MP_T / 2 + TAPER_MARGIN
    y_end = L + FG + D_LEN

    def z(y):
        if y < a_flat:
            return _scurve(y, -A_BACK - BRIDGE_BLEND, BRIDGE_T, a_flat, TOP)
        if y <= b_flat:
            return TOP
        if y < yc0 - BRIDGE_BLEND:
            return _scurve(y, b_flat, TOP, yb1 + BRIDGE_BLEND, BRIDGE_T)
        if y < c_flat:
            return _scurve(y, yc0 - BRIDGE_BLEND, BRIDGE_T, c_flat, TOP)
        if y <= d_flat:
            return TOP
        return _scurve(y, d_flat, TOP, y_end, D_END_Z)

    y_start = -A_BACK - back_ext - 1
    ys = sorted(set([y_start, a_flat, b_flat, c_flat, d_flat, y_end + 1]
                    + [-A_BACK - BRIDGE_BLEND + i * 0.25
                       for i in range(int((y_end + A_BACK + BRIDGE_BLEND) / 0.25) + 1)]))
    return [(y, z(y)) for y in ys]


def envelope(fp):
    prof = height_profile(fp, fp.get("conn_len", 0.0))
    pts = [(prof[0][0], -1.0)] + prof + [(prof[-1][0], -1.0)]
    return yz_prism(pts, BIG / 2)


def round_top_edges(y0, y1, half_w, r):
    """Prism along Y whose cross-section is the holder width with rounded top corners."""
    return box(-half_w, half_w, y0, y1, -1.0, TOP).edges("|Y and >Z").fillet(r)


# =====================================================================================
# finger
# =====================================================================================
def finger_params(finger="index", **overrides):
    fp = dict(FINGERS[finger])
    fp.update(overrides)
    fp["name"] = finger
    return fp


def make_finger(finger="index", marks=True, conn_len=0.0, **overrides):
    """Return dict with the separate bodies and the merged part ('part').
    Origin: centre of f1 (X=Y=0), Z=0 = bottom face.
    conn_len > 0 adds a flat strip (A_WIDTH wide, BRIDGE_T thick) from A's back end
    toward -Y, which A blends into, for attaching the finger to the electronics box."""
    fp = finger_params(finger, **overrides)
    fp["conn_len"] = conn_len
    L = fp["L"]
    env = envelope(fp)
    yb1, yc0 = b_front(fp), L - FG - C_LEN
    A = make_A(fp, marks).intersect(env).intersect(round_top_edges(-A_BACK - 1, 0, A_WIDTH / 2, ROUND_AB))
    B = make_B(fp, marks).intersect(env).intersect(round_top_edges(0, yb1 + 1, B_WIDTH / 2, ROUND_AB))
    C = make_C(fp, marks).intersect(env).intersect(round_top_edges(yc0 - 1, L, CD_WIDTH / 2, ROUND_CD))
    D = make_D(fp, marks).intersect(env).intersect(round_top_edges(L, L + 20, CD_WIDTH / 2, ROUND_CD))
    bridge = make_bridge(yb1, yc0, TOP).intersect(env)
    f1, f2 = make_flexure(0.0, (fp["trim_A"], fp["trim_B"])), make_flexure(L)
    part = A.union(f1).union(B).union(bridge).union(C).union(f2).union(D)
    if conn_len > 0:
        y0, y1 = -A_BACK + 0.3, -A_BACK - conn_len
        pts = [(-A_WIDTH / 2, y0), (A_WIDTH / 2, y0), (CONN_W / 2, y1), (-CONN_W / 2, y1)]
        conn = cq.Workplane("XY").polyline(pts).close().extrude(TOP).intersect(env)
        part = part.union(conn)
    return dict(A=A, B=B, C=C, D=D, f1=f1, f2=f2, bridge=bridge, part=part, fp=fp,
                bridge_y=(yb1, yc0))


def hand_layout():
    """Box position and each finger's (x, y, yaw, conn_len).  Each finger is rotated about
    its own f1 centre; its strip runs back along the finger axis into the box."""
    rear = {}
    for n, (x, y) in HAND_MCP.items():
        a = math.radians(FINGER_SPREAD[n])
        rear[n] = y - A_BACK * math.cos(a)      # Y of A's back end (on the axis)
    box_front = min(rear.values()) - BOX_GAP
    lay, ends = {}, []
    for n, (x, y) in HAND_MCP.items():
        a = math.radians(FINGER_SPREAD[n])
        c = math.cos(a)
        # axis length from f1 back to the box front, plus enough to bury the slanted end
        reach = (y - box_front) / c + (CONN_W / 2) * abs(math.tan(a)) + 0.5
        xe = x - (y - box_front) * math.tan(a)    # strip centre where it meets the box
        ends += [xe - CONN_W / 2 / c - 1.0, xe + CONN_W / 2 / c + 1.0]
        lay[n] = dict(x=x, y=y, yaw=-FINGER_SPREAD[n], spread=FINGER_SPREAD[n],
                      conn_len=reach - A_BACK)
    x0, x1 = min(ends), max(ends)
    bw = max(BOX_W, x1 - x0)
    bx = (x0 + x1) / 2
    return dict(fingers=lay, box=(bx - bw / 2, bx + bw / 2, box_front - BOX_L, box_front, 0.0, BOX_H))


def make_hand(fingers=None):
    """All finger parts on their knuckle positions, joined by flat strips to a cuboid
    electronics box.  Origin: middle-finger f1 centre, Z = 0 bottom face."""
    lay = hand_layout()
    hand = box(*lay["box"])
    placed = {}
    for n in fingers or HAND_MCP:
        p = lay["fingers"][n]
        f = make_finger(n, conn_len=p["conn_len"])["part"]
        if p["yaw"]:
            f = f.rotate((0, 0, 0), (0, 0, 1), p["yaw"])
        placed[n] = f.translate((p["x"], p["y"], 0))
    # gaps between neighbouring finger parts (above the box, Y > box front)
    cut = box(-200, 200, lay["box"][3] + 0.5, 200, -1, 20)
    names = list(placed)
    lay["neighbour_gap"] = {f"{a}-{b}": _dist(placed[a].intersect(cut), placed[b].intersect(cut))
                            for a, b in zip(names, names[1:])}
    for f in placed.values():
        hand = hand.union(f)
    return hand, lay


def make_coupon(clr_magnet=CLR_MAGNET, clr_sensor=CLR_SENSOR):
    """Fit-test coupon: one sensor pocket + lead slot + groove, one f1 joint, one magnet
    pocket.  Same heights as the real part."""
    sp_w, sp_t, sp_top = SENSOR_W + 2 * clr_sensor, SENSOR_T + 2 * clr_sensor, Z_C + SENSOR_H / 2 + clr_sensor
    mp_w, mp_t, mp_top = MAGNET_D + 2 * clr_magnet, MAGNET_L + 2 * clr_magnet, Z_C + MAGNET_D / 2 + clr_magnet
    w = sp_w + 2 * WALL2
    a = box(-w / 2, w / 2, -7.0, -FG, 0, TOP).cut(top_chamfer_wedge(-FG, +1))
    by = sensor_body_y(-SENS_A, +1)
    a = a.cut(pocket(0, by, sp_w, sp_t, sp_top))
    a = a.cut(box(-LEAD_SLOT_X / 2, LEAD_SLOT_X / 2, by - LEAD_SLOT_Y / 2, by + LEAD_SLOT_Y / 2, sp_top - 0.5, TOP + 1))
    a = a.cut(box(-GROOVE_W / 2, GROOVE_W / 2, -8, by - sp_t / 2 - WALL1, TOP - GROOVE_D, TOP + 1))
    b = box(-w / 2, w / 2, FG, 7.0, 0, TOP).cut(top_chamfer_wedge(FG, -1))
    b = b.cut(magnet_pocket(0, MAG_B, clr=clr_magnet))
    b = b.cut(mark("N", 0, MAG_B + mp_t / 2 + 0.7 + MARK_SIZE / 2))
    return a.union(make_flexure(0)).union(b)


# =====================================================================================
# clearance checks
# =====================================================================================
def _dist(s1, s2):
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    d = BRepExtrema_DistShapeShape(s1.val().wrapped, s2.val().wrapped)
    d.Perform()
    v = d.Value()
    if v < 1e-4:   # touching or overlapping: report negative overlap volume as -1
        inter = s1.intersect(s2)
        try:
            vol = inter.val().Volume()
        except Exception:
            vol = 0.0
        return -vol if vol > 1e-6 else 0.0
    return v


def _sweep(fixed, moving, axis_p0, axis_p1, angles):
    res = []
    for ang in angles:
        m = moving.rotate(axis_p0, axis_p1, ang) if ang else moving
        res.append((ang, _dist(fixed, m)))
    worst = min(res, key=lambda r: r[1])
    return dict(min=worst[1], at=worst[0], rest=res[0][1] if res[0][0] == 0 else None,
                max=max(r[1] for r in res), samples=res)


def _rng(a, b, step):
    n = int(round(abs(b - a) / step))
    return [a + (b - a) * i / n for i in range(n + 1)]


def check_clearances(f, step=2.0):
    """Rigid rotation of the moving holder about its flexure centre line.
    + angle about +X = fingertip UP (hyper-extension), - = flex (tip down)."""
    fp = f["fp"]
    L, S = fp["L"], fp["splay"]
    A, B, C, D = f["A"], f["B"], f["C"], f["D"]
    x1, z = (0, 0, Z_MID), (1, 0, Z_MID)
    out = {}
    out["f1_flex"] = _sweep(A, B, x1, z, [-a for a in _rng(0, FLEX_RANGE, step)])
    out["f1_hyper"] = _sweep(A, B, x1, z, _rng(0, HYPER_RANGE, 1.0))
    out["f1_splay"] = _sweep(A, B, (0, 0, 0), (0, 0, 1), _rng(-S, S, step))
    x2, z2 = (0, L, Z_MID), (1, L, Z_MID)
    out["f2_flex"] = _sweep(C, D, x2, z2, [-a for a in _rng(0, FLEX_RANGE, step)])
    out["f2_hyper"] = _sweep(C, D, x2, z2, _rng(0, HYPER_RANGE, 1.0))
    return out


# =====================================================================================
# geometry reports
# =====================================================================================
def bridge_bow(free_len, shorten, n_arch):
    """Height of each arch when a clamped strip of free_len is shortened by `shorten`,
    assuming n_arch equal arches of shape z = H/2 (1 - cos(2 pi y / c))."""
    s, c = free_len / n_arch, (free_len - shorten) / n_arch
    lo, hi = 0.0, s
    for _ in range(60):
        H = (lo + hi) / 2
        n = 400
        ln = sum(math.hypot(c / n, H / 2 * (math.cos(2 * math.pi * (i + 1) / n) - math.cos(2 * math.pi * i / n)))
                 for i in range(n))
        lo, hi = (H, hi) if ln < s else (lo, H)
    return H


def wall_report(fp):
    """Thinnest walls around pockets, in plan, incl. the radial splay trims."""
    def line_dist(px, py, alpha):   # distance from corner to the radial line, + = inside material
        a = math.radians(alpha)
        return abs(py) * math.cos(a) - abs(px) * math.sin(a)
    sp_corner = (SEP / 2 + SP_W / 2, SENS_A - SP_T / 2)
    mp_corner = (MAG_SEP / 2 + MP_W / 2, MAG_B - MP_T / 2)
    sens_corner = (SEP / 2 + SENSOR_W / 2, SENS_A - SENSOR_T / 2)
    mag_corner = (MAG_SEP / 2 + MAGNET_D / 2, MAG_B - MAGNET_L / 2)
    return {
        "A pocket -> f1 gap (Y)": SENS_A - SP_T / 2 - FG,
        "B pocket -> f1 gap (Y)": MAG_B - MP_T / 2 - FG,
        "A sensor pockets shared wall (X)": SEP - SP_W,
        "A outer side wall (X)": WALL2,
        "B outer side wall (X)": WALL2,
        "A pocket corner -> splay trim": line_dist(*sp_corner, fp["trim_A"]),
        "B pocket corner -> splay trim": line_dist(*mp_corner, fp["trim_B"]),
        "A sensor body corner -> splay trim": line_dist(*sens_corner, fp["trim_A"]),
        "B magnet corner -> splay trim": line_dist(*mag_corner, fp["trim_B"]),
        "C/D side wall (X)": (CD_WIDTH - SP_W) / 2,
        "roof over pockets (Z)": TOP - SP_TOP,
        "groove start behind sensor pocket (Y wall)": WALL1,
    }


# =====================================================================================
# previews
# =====================================================================================
VIEWS = {   # name: (screen-right vector, screen-up vector); viewer sits at right x up
    "top": ((0, 1, 0), (-1, 0, 0), "Y (mm)", "X (mm, + = little-finger side, down)"),
    "side": ((0, 1, 0), (0, 0, 1), "Y (mm)", "Z (mm)  [seen from +X]"),
    "bottom": ((0, 1, 0), (1, 0, 0), "Y (mm)", "X (mm)  [seen from below]"),
    "iso": (None, None, "", ""),
}


def _iso_basis():
    import numpy as np
    eye = np.array([0.9, -0.6, 1.0]); eye /= np.linalg.norm(eye)
    r = np.cross([0, 0, 1], eye); r /= np.linalg.norm(r)
    return r, np.cross(eye, r)


def render_png(shape, path, title):
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    verts, tris = shape.val().tessellate(0.02, 0.2)
    V = np.array([(v.x, v.y, v.z) for v in verts])
    P = V[np.array(tris)]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    bb = shape.val().BoundingBox()
    fig = plt.figure(figsize=(16, 11))
    hr = [bb.xlen, bb.zlen, bb.xlen, 0.55 * bb.ylen * 0.5]
    gs = fig.add_gridspec(4, 1, height_ratios=hr)
    for i, name in enumerate(["top", "side", "bottom", "iso"]):
        ax = fig.add_subplot(gs[i])
        r, u, xl, yl = VIEWS[name]
        r, u = (_iso_basis() if r is None else (np.array(r, float), np.array(u, float)))
        e = np.cross(r, u)                      # toward the viewer
        X, Y, D = P @ r, P @ u, P @ e
        facing = (n @ e) > 0
        lt = np.array(r) * -0.35 + np.array(u) * 0.45 + e * 0.82
        lt /= np.linalg.norm(lt)
        light = np.clip(n @ lt, 0, 1)
        order = np.argsort(D.mean(axis=1))      # far first
        order = order[facing[order]]
        dn = D.mean(axis=1)[order]
        depth = (dn.max() - dn) / max(dn.max() - dn.min(), 1e-6)   # 0 = nearest
        recessed = np.where(dn.max() - dn > 0.05, 0.8, 1.0)        # even 0.3 mm recesses show
        shade = (0.25 + 0.75 * light[order]) * (1.0 - 0.45 * depth) * recessed
        cols = np.outer(shade, [0.30, 0.58, 0.88])
        polys = np.stack([X[order], Y[order]], axis=-1)
        ax.add_collection(PolyCollection(polys, facecolors=cols, edgecolors=cols, linewidths=0.15))
        ax.set_xlim(X.min() - 1, X.max() + 1); ax.set_ylim(Y.min() - 1, Y.max() + 1)
        ax.set_aspect("equal")
        ax.set_title(f"{name} view", fontsize=9, loc="left")
        ax.tick_params(labelsize=7)
        ax.set_xlabel(xl, fontsize=7); ax.set_ylabel(yl, fontsize=7)
        if name == "iso":
            ax.axis("off")
        else:
            ax.grid(True, lw=0.3, alpha=0.4)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def render_sections(part, L, path, title):
    """Cross-sections (thin slabs) through the pocket centres, seen from the hand side (-Y)."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    cuts = [("A: base sensors, Y = %.2f" % -SENS_A, -SENS_A),
            ("B: base magnets, Y = %.2f" % MAG_B, MAG_B),
            ("C: middle sensor, Y = %.2f" % (L - SENS_A), L - SENS_A),
            ("D: middle magnet, Y = %.2f" % (L + MAG_B), L + MAG_B)]
    fig, axes = plt.subplots(1, 4, figsize=(16, 4.2))
    r, u = np.array([1.0, 0, 0]), np.array([0, 0, 1.0])
    for ax, (name, ys) in zip(axes, cuts):
        slab = part.intersect(box(-BIG / 2, BIG / 2, ys, ys + 0.3, -1, 10))
        verts, tris = slab.val().tessellate(0.01, 0.1)
        V = np.array([(v.x, v.y, v.z) for v in verts]); P = V[np.array(tris)]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
        keep = n[:, 1] < -0.9                              # the cut face looking at -Y
        polys = np.stack([P[keep] @ r, P[keep] @ u], axis=-1)
        ax.add_collection(PolyCollection(polys, facecolors=(0.30, 0.58, 0.88),
                                         edgecolors=(0.30, 0.58, 0.88), linewidths=0.2))
        ax.set_xlim(-6.5, 6.5); ax.set_ylim(-0.5, 5.5); ax.set_aspect("equal")
        ax.axhline(Z_C, color="r", lw=0.6, ls="--")
        ax.text(-6.3, Z_C + 0.1, "element / magnet centre Z = %.2f" % Z_C, color="r", fontsize=6)
        ax.set_title(name, fontsize=9); ax.tick_params(labelsize=7)
        ax.set_xlabel("X (mm)", fontsize=7); ax.set_ylabel("Z (mm)", fontsize=7)
        ax.grid(True, lw=0.3, alpha=0.4)
    fig.suptitle(title + "  - sections seen from the hand side (white = pocket / slot / groove)", fontsize=10)
    fig.tight_layout(); fig.savefig(path, dpi=130); plt.close(fig)


def render_flexures(part, L, path, title):
    """Plan section through the flexure layer at f1 and f2."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5))
    for ax, (yc, t) in zip(axs, [(0.0, "f1"), (L, "f2")]):
        slab = part.intersect(box(-20, 20, yc - 6, yc + 6, FLEX_T / 4, FLEX_T * 0.6))
        v, tr = slab.val().tessellate(0.005, 0.05)
        V = np.array([(p.x, p.y, p.z) for p in v]); P = V[np.array(tr)]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        k = n[:, 2] > 0
        ax.add_collection(PolyCollection(P[k][:, :, [1, 0]], facecolors="#4a90d9",
                                         edgecolors="#4a90d9", lw=0.2))
        ax.set_xlim(yc - 5, yc + 5); ax.set_ylim(-6, 6); ax.set_aspect("equal"); ax.grid(lw=0.3)
        ax.set_title(f"{t}: plan section through the flexure layer", fontsize=9)
        ax.set_xlabel("Y (mm)", fontsize=8); ax.set_ylabel("X (mm)", fontsize=8)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout(); fig.savefig(path, dpi=130); plt.close(fig)


def export_svgs(shape, stem):
    for name, (proj, _) in [("top", ((0, 0, 1), None)), ("bottom", ((0, 0, -1), None)),
                            ("side", ((-1, 0, 0), None))]:
        s = shape.rotate((0, 0, 0), (0, 0, 1), -90) if name != "side" else shape
        cq.exporters.export(s, f"{stem}_{name}.svg",
                            opt=dict(projectionDir=proj, showHidden=(name != "bottom"),
                                     width=1000, height=300, marginLeft=20, marginTop=20,
                                     strokeWidth=0.15, hiddenColor=(170, 170, 170), showAxes=False))


# =====================================================================================
# main
# =====================================================================================
def export_part(shape, name, outdir, title):
    os.makedirs(f"{outdir}/step", exist_ok=True)
    os.makedirs(f"{outdir}/stl", exist_ok=True)
    os.makedirs(f"{outdir}/preview", exist_ok=True)
    cq.exporters.export(shape, f"{outdir}/step/{name}.step")
    cq.exporters.export(shape, f"{outdir}/stl/{name}.stl", tolerance=0.01, angularTolerance=0.1)
    render_png(shape, f"{outdir}/preview/{name}.png", title)
    export_svgs(shape, f"{outdir}/preview/{name}")


def bbox(s):
    b = s.val().BoundingBox()
    return dict(x=(b.xmin, b.xmax), y=(b.ymin, b.ymax), z=(b.zmin, b.zmax))


def main(fingers=None, check=True):
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "out")
    results = {}
    for name in fingers or FINGERS:
        f = make_finger(name)
        fp = f["fp"]
        n_solids = len(f["part"].solids().vals())
        export_part(f["part"], f"finger_{name}", out, f"{name} finger part (L = {fp['L']} mm)")
        render_sections(f["part"], fp["L"], f"{out}/preview/finger_{name}_sections.png",
                        f"{name} finger part")
        render_flexures(f["part"], fp["L"], f"{out}/preview/finger_{name}_flexures.png",
                        f"{name} finger part")
        r = dict(fp=fp, solids=n_solids, volume_mm3=f["part"].val().Volume())
        r["bbox"] = {k: bbox(f[k]) for k in ("A", "B", "C", "D", "part")}
        y0, y1 = f["bridge_y"]
        free = y1 - y0
        r["bridge"] = dict(y=(y0, y1), free_len=free, L_built=fp["L"])
        for lab, Lr in (("rest_big", fp["L_big"]), ("rest_small", fp["L_small"])):
            r["bridge"][lab] = {n: bridge_bow(free, fp["L"] - Lr, n) for n in (1, 2)}
        # fist: the reserve shrinks with the hand; slack left = built - needed
        r["bridge"]["fist_slack_big"] = fp["L"] - fp["L_big"] - fp["reserve"]
        r["bridge"]["fist_slack_small"] = fp["L"] - fp["L_small"] * (1 + fp["reserve"] / fp["L_big"])
        b = r["bridge"]
        print(f"  {name}: L built {fp['L']:.1f}, bridge free {free:.1f}; arch at rest 95M "
              f"{b['rest_big'][1]:.1f} (2 arches {b['rest_big'][2]:.1f}), 5F {b['rest_small'][1]:.1f} "
              f"(2 arches {b['rest_small'][2]:.1f}); fist slack 95M {b['fist_slack_big']:.1f}, 5F {b['fist_slack_small']:.1f}")
        r["walls"] = wall_report(fp)
        if check:
            nm = make_finger(name, marks=False)
            r["clearance"] = check_clearances(nm)
            for k, v in r["clearance"].items():
                print(f"  {name:6s} {k:9s} min {v['min']:+.3f} mm at {v['at']:+6.1f} deg")
        results[name] = r
        print(name, "done, solids:", n_solids)
    coupon = make_coupon()
    export_part(coupon, "fit_test_coupon", out, "fit-test coupon")
    with open(os.path.join(out, "clearance_" + "_".join(results) + ".json"), "w") as fh:
        json.dump(results, fh, indent=1, default=float)
    return results


if __name__ == "__main__":
    import sys
    # python finger_part.py            -> index only
    # python finger_part.py all        -> all four fingers
    # python finger_part.py ring little
    # python finger_part.py hand       -> all fingers + the one-piece hand with box
    args = sys.argv[1:] or ["index"]
    if args == ["hand"]:
        main(list(FINGERS))
        here = os.path.dirname(os.path.abspath(__file__))
        hand, lay = make_hand()
        print("hand solids:", len(hand.solids().vals()), "bbox:", bbox(hand))
        export_part(hand, "hand", os.path.join(here, "out"), "one-piece hand (median hand layout)")
        with open(os.path.join(here, "out", "hand_layout.json"), "w") as fh:
            json.dump(lay, fh, indent=1)
    else:
        main(list(FINGERS) if args == ["all"] else args)
