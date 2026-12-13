"""
Fit test of the glove parts on a rigged 3D hand (hand_model.py, WebXR generic hand, right).

What it does
  1. Poses the model hand to the rest fan measured on the user's photo (FINGER_SPREAD).
  2. Measures knuckle positions, dorsal skin heights and phalanx lengths, and compares them
     with the layout in finger_part.py.
  3. Places the electronics module (hand_module.py) on the back of the hand, with a saddle
     bottom that follows the skin, and the four finger parts on their bones.
  4. Bends the fingers and works out where the flexures must sit (on the apex where the two
     dorsal skin lines meet), and how far each holder must slide on the skin / how much the
     bridge and the box strips must change length.
  5. Renders rest and fist, writes GLB scenes, STEP/STL of the module, and a JSON summary.

Part placement ("chain" model): A lies on the metacarpal's dorsal skin line, B+C on the
proximal phalanx's, D on the middle phalanx's.  f1 sits where the metacarpal and proximal
lines meet, f2 where the proximal and middle lines meet.  This is how a kinked part lies on
a bent finger when it is free to slide; the slides it needs are reported.

Run:  python hand_fit.py
"""
import json
import math
import os

import numpy as np
import trimesh

import finger_part as fpm
import hand_model as hm
import hand_module as hmod

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out", "fit")
FINGERS = ["index", "middle", "ring", "little"]

# module position on the back of the hand (glove frame); front edge behind the A holders
MOD_XC = 2.0
MOD_FRONT = -38.0
# Bridge B->C and strip A->module are printed flat and LONGER than needed at rest; the extra
# length arches up and is taken back as the finger bends (see finger_part.FINGERS reserve).
BRIDGE_ARCHES = 1          # 1 = free single arch; 2 = middle of the bridge held down (tab)
STRIP_RESERVE = 13.0       # extra strip length (fist needs up to 11 mm on the test hand)

POSES = {
    "rest": {},
    "mcp45": dict(mcp=45),
    "mcp90": dict(mcp=90),
    "pip100": dict(pip=100),
    "fist": dict(mcp=90, pip=100, dip=60),
    "hyper15": dict(mcp=-15),
}


# ---------------------------------------------------------------------------------------
def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def frame(origin, ydir, zhint):
    y = unit(ydir)
    z = unit(zhint - np.dot(zhint, y) * y)
    x = np.cross(y, z)
    R = np.c_[x, y, z]
    return origin, R


def closest_mid(p1, d1, p2, d2):
    """Midpoint of the closest points of two lines (and their gap)."""
    w = p1 - p2
    a, b, c, d, e = d1 @ d1, d1 @ d2, d2 @ d2, d1 @ w, d2 @ w
    den = a * c - b * b
    s = (b * e - c * d) / den
    t = (a * e - b * d) / den
    q1, q2 = p1 + s * d1, p2 + t * d2
    return (q1 + q2) / 2, np.linalg.norm(q1 - q2)


def dorsal_line(H, M, bone, j0, j1):
    """Dorsal skin line of `bone`: through the skin points above joints j0 and j1, using the
    bone's own dorsal axis (so the line moves rigidly with the bone)."""
    y = H.joint(M, bone)[2]
    a = H.joint(M, j0)[0] + y * H.h[j0]
    b = H.joint(M, j1)[0] + y * H.h[j1]
    return a, unit(b - a), y


def apex(c, n1, n2, h):
    """Where two dorsal skin planes (unit normals n1, n2, both at distance h from the joint
    centre c) meet: the top of the knuckle.  Knuckle = circle of radius h about the joint."""
    return c + h * (n1 + n2) / (1.0 + n1 @ n2)


def signed_angle(d0, d1, dorsal0):
    a = math.degrees(math.acos(np.clip(d0 @ d1, -1, 1)))
    return -a if d1 @ dorsal0 > 0 else a        # + = flexion (tip toward the palm)


def finger_lines(H, M, f):
    """Bone axes, knuckle apexes f1 (MCP) and f2 (PIP), joint angles."""
    c = hm.CHAIN[f]
    J = [H.joint(M, n) for n in c]        # (pos, flex axis, dorsal, bone dir)
    m, p, i = J[0], J[1], J[2]
    f1 = apex(p[0], m[2], p[2], H.h[c[1]])
    f2 = apex(i[0], p[2], i[2], H.h[c[2]])
    dB = unit(f2 - f1)                     # B..C lie on the skin line from f1 to f2
    return dict(Lm=(f1, m[3], m[2]), Lp=(f1, dB, p[2]), Li=(f2, i[3], i[2]), f1=f1, f2=f2,
                gap1=0.0, gap2=0.0, th1=signed_angle(m[3], p[3], m[2]),
                th2=signed_angle(p[3], i[3], p[2]), mcp=p[0], pip=i[0])


def rest_fan(H):
    """Abduction offsets that turn the model's rest fan into FINGER_SPREAD (plan yaw of the
    proximal phalanx, glove frame).  Two passes (the abduction axis is tilted)."""
    abd = {f: 0.0 for f in FINGERS}
    for _ in range(3):
        M = H.pose({f: dict(abd=abd[f]) for f in FINGERS})
        for f in FINGERS:
            d = H.joint(M, hm.CHAIN[f][1])[3]
            yaw = math.degrees(math.atan2(d[0], d[1]))
            abd[f] += fpm.FINGER_SPREAD[f] - yaw
    return abd


# ---------------------------------------------------------------------------------------
def cq_mesh(shape, tol=0.05):
    vs, ts = shape.val().tessellate(tol, 0.3)
    return trimesh.Trimesh(np.array([[v.x, v.y, v.z] for v in vs]), np.array(ts), process=False)


def apply(mesh, origin, R, shift=(0, 0, 0)):
    m = mesh.copy()
    m.vertices = (m.vertices - np.asarray(shift)) @ R.T + origin
    return m


def blend(mesh, T0, T1, y0, y1, shift1, shift0=(0, 0, 0), arch=None):
    """Place a part that spans two bodies: vertices blend from body 0 (at y <= y0) to body 1
    (y >= y1).  Shows a bridge or flexure that is stretched / squeezed."""
    m = mesh.copy()
    v = m.vertices
    t = np.clip((v[:, 1] - y0) / (y1 - y0), 0, 1)[:, None]
    p0 = (v - np.asarray(shift0)) @ T0[1].T + T0[0]
    p1 = (v - np.asarray(shift1)) @ T1[1].T + T1[0]
    m.vertices = (1 - t) * p0 + t * p1
    if arch:            # (height, number of arches, up vector): bow the strip up
        H, n, up = arch
        m.vertices += (H / 2 * (1 - np.cos(2 * np.pi * n * t)))[:, :1] * np.asarray(up)[None, :]
    return m


def skin_top(mesh, xy, z0=80.0):
    """Highest skin point straight below each (x, y) (NaN if no hit)."""
    xy = np.atleast_2d(xy)
    o = np.c_[xy, np.full(len(xy), z0)]
    loc, ri, _ = mesh.ray.intersects_location(o, np.tile([0, 0, -1.0], (len(o), 1)))
    z = np.full(len(o), np.nan)
    for p, i in zip(loc, ri):
        z[i] = p[2] if np.isnan(z[i]) else max(z[i], p[2])
    return z


def ribbon(path, width, thick):
    """Flat strip along a 3D polyline (bottom on the path), normal ~ +Z."""
    path = np.asarray(path)
    n = len(path)
    t = np.gradient(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    side = np.cross(t, [0, 0, 1.0])
    side /= np.linalg.norm(side, axis=1)[:, None]
    up = np.cross(side, t)
    V = []
    for p, s, u in zip(path, side, up):
        for a, b in ((-1, 0), (1, 0), (1, 1), (-1, 1)):
            V.append(p + a * s * width / 2 + b * u * thick)
    F = []
    for i in range(n - 1):
        for k in range(4):
            a, b = 4 * i + k, 4 * i + (k + 1) % 4
            c, d = a + 4, b + 4
            F += [[a, c, b], [b, c, d]]
    F += [[0, 2, 1], [0, 3, 2], [4 * (n - 1), 4 * (n - 1) + 1, 4 * (n - 1) + 2],
          [4 * (n - 1), 4 * (n - 1) + 2, 4 * (n - 1) + 3]]
    m = trimesh.Trimesh(np.array(V), np.array(F), process=False)
    m.fix_normals()
    return m


def drape(hmesh, p0, p1, n=30, lift=0.0):
    """Polyline from p0 to p1 lying on the skin (follows the top surface)."""
    s = np.linspace(0, 1, n)[:, None]
    P = (1 - s) * p0 + s * p1
    z = skin_top(hmesh, P[:, :2])
    z = np.where(np.isnan(z), P[:, 2], z) + lift
    # blend toward the exact end points (holder bottoms)
    w = np.sin(np.pi * s[:, 0])
    P[:, 2] = np.maximum(w * z + (1 - w) * P[:, 2], z)
    P[0, 2], P[-1, 2] = p0[2], p1[2]
    return P


# ---------------------------------------------------------------------------------------
def place_module(hmesh):
    """Module transform and saddle so the module sits on the skin + glove gap."""
    yc = MOD_FRONT - hmod.OUT_Y / 2
    xs = np.linspace(-hmod.OUT_X / 2, hmod.OUT_X / 2, 23)
    ys = np.linspace(-hmod.OUT_Y / 2, hmod.OUT_Y / 2, 9)
    X, Y = np.meshgrid(xs, ys)
    Z = skin_top(hmesh, np.c_[X.ravel() + MOD_XC, Y.ravel() + yc]).reshape(X.shape)
    # tilt about X to follow the skin slope along Y (least squares)
    c = np.polyfit(Y.ravel(), Z.ravel(), 1)[0]
    alpha = math.atan(c)
    Zr = Z - c * Y                                 # skin height in the tilted frame (approx.)
    prof = np.nanmax(Zr, axis=0) + hmod.GLOVE_GAP  # highest skin along Y for each x
    zf = np.nanmax(prof) + hmod.FLOOR + hmod.SADDLE_MIN   # inside floor
    saddle = lambda x: float(np.interp(x, xs, prof - zf))
    R = np.array([[1, 0, 0], [0, math.cos(alpha), -math.sin(alpha)], [0, math.sin(alpha), math.cos(alpha)]])
    origin = np.array([MOD_XC, yc, zf])
    gaps = (Zr + hmod.GLOVE_GAP)                  # for the report: worst gap skin->bottom
    worst_gap = float(np.nanmax(prof[None, :] - gaps))
    return dict(origin=origin, R=R, saddle=saddle, tilt=math.degrees(alpha), zf=zf,
                arch=float(np.nanmax(prof) - np.nanmin(prof)), worst_gap=worst_gap,
                front_y=MOD_FRONT, xc=MOD_XC)


def strip_entries(mod):
    """Where the finger strips enter the module front (glove frame, bottom)."""
    xs = np.linspace(-hmod.IN_X / 2 + 5, hmod.IN_X / 2 - 5, 4)
    out = {}
    for f, x in zip(FINGERS, xs):
        p = mod["origin"] + mod["R"] @ np.array([x, hmod.OUT_Y / 2, -hmod.FLOOR])
        out[f] = p
    return out


# ---------------------------------------------------------------------------------------
def render(items, path, views, title, size=(16, 6)):
    """items: list of (trimesh, rgb).  Painter's algorithm with back-face culling."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection

    fig, axs = plt.subplots(1, len(views), figsize=size)
    axs = np.atleast_1d(axs)
    light = unit([0.3, -0.4, 1.0])
    for ax, (name, d, up) in zip(axs, views):
        d = unit(d)
        right = unit(np.cross(d, up))
        upv = np.cross(right, d)
        polys, cols, depth = [], [], []
        for m, rgb in items:
            T = m.vertices[m.faces]
            n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
            nn = np.linalg.norm(n, axis=1)
            ok = nn > 1e-12
            n[ok] /= nn[ok][:, None]
            vis = (n @ -d) > 0
            T, n = T[vis], n[vis]
            shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
            P = np.stack([T @ right, T @ upv], axis=-1)
            polys.append(P)
            cols.append(np.clip(np.outer(shade, rgb), 0, 1))
            depth.append((T @ d).mean(axis=1))
        P = np.concatenate(polys)
        C = np.concatenate(cols)
        D = np.concatenate(depth)
        o = np.argsort(-D)
        ax.add_collection(PolyCollection(P[o], facecolors=C[o], edgecolors=C[o], linewidths=0.2))
        allp = P.reshape(-1, 2)
        ax.set_xlim(allp[:, 0].min() - 3, allp[:, 0].max() + 3)
        ax.set_ylim(allp[:, 1].min() - 3, allp[:, 1].max() + 3)
        ax.set_aspect("equal")
        ax.set_title(name, fontsize=10)
        ax.axis("off")
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


SKIN = (0.93, 0.78, 0.66)
TPU = (0.25, 0.45, 0.85)
STRIP = (0.35, 0.65, 0.95)
BOXC = (0.55, 0.55, 0.58)
LIDC = (0.75, 0.75, 0.78)
PCB = (0.1, 0.55, 0.2)
VIEWS = [("top", (0, 0, -1), (0, 1, 0)),
         ("from the thumb side", (1, 0, 0), (0, 0, 1)),
         ("3/4 view", (0.55, 0.65, -0.55), (0, 0, 1))]


# ---------------------------------------------------------------------------------------
def main():
    os.makedirs(OUT, exist_ok=True)
    H = hm.Hand(1.0)
    abd = rest_fan(H)
    base = {f: dict(abd=abd[f]) for f in FINGERS}
    M_rest = H.pose(base)
    hrest = H.mesh(M_rest)
    res = dict(model="WebXR generic-hand (right), W3C webxr-input-profiles, scale 1.0",
               rest_abd_added=abd)

    # ---- 1. hand measurements vs the layout ------------------------------------------
    wrist = H.joint(M_rest, "wrist")[0]
    tip = H.joint(M_rest, "middle-finger-tip")[0]
    res["hand_length_wrist_joint_to_tip_joint"] = float(np.linalg.norm(tip - wrist))
    sec = hrest.section(plane_origin=[0, -8, 0], plane_normal=[0, 1, 0])
    loops = [p for p in sec.discrete if p[:, 0].min() > -40]   # skip the thumb
    res["breadth_at_knuckles"] = float(max(p[:, 0].max() for p in loops) - min(p[:, 0].min() for p in loops))
    lines_rest = {f: finger_lines(H, M_rest, f) for f in FINGERS}
    meas = {}
    for f in FINGERS:
        L = lines_rest[f]
        c = hm.CHAIN[f]
        meas[f] = dict(f1=L["f1"].round(1).tolist(), layout_f1=list(fpm.HAND_MCP[f]),
                       L_rest=float(np.linalg.norm(L["f2"] - L["f1"])),
                       L_build=fpm.FINGERS[f]["L"], L_small=fpm.FINGERS[f]["L_small"],
                       h_mcp=H.h[c[1]], h_pip=H.h[c[2]], h_dip=H.h[c[3]],
                       rest_mcp=L["th1"], rest_pip=L["th2"], line_gap=(L["gap1"], L["gap2"]))
    res["fingers"] = meas
    thumb = H.joint(M_rest, "thumb-metacarpal")[0]
    res["thumb_cmc"] = thumb.round(1).tolist()

    # ---- 2. module ---------------------------------------------------------------------
    mod = place_module(hrest)
    parts = hmod.make_module(mod["saddle"])
    res["module"] = dict(outer=[hmod.OUT_X, hmod.OUT_Y], inside_h=hmod.IN_Z, tilt_deg=mod["tilt"],
                         arch_under_module=mod["arch"], worst_gap=mod["worst_gap"],
                         height_above_skin=float(mod["zf"] + hmod.IN_Z + hmod.LID
                                                 - np.nanmin(skin_top(hrest, [[MOD_XC, MOD_FRONT - hmod.OUT_Y / 2]]))),
                         centre=mod["origin"].round(1).tolist())
    import cadquery as cq
    os.makedirs(os.path.join(HERE, "out", "step"), exist_ok=True)
    os.makedirs(os.path.join(HERE, "out", "stl"), exist_ok=True)
    for k in ("base", "lid"):
        cq.exporters.export(parts[k], os.path.join(HERE, "out", "step", f"module_{k}.step"))
        cq.exporters.export(parts[k], os.path.join(HERE, "out", "stl", f"module_{k}.stl"))
    mod_meshes = [(apply(cq_mesh(parts["base"]), mod["origin"], mod["R"]), BOXC),
                  (apply(cq_mesh(parts["mux"]), mod["origin"], mod["R"]), PCB),
                  (apply(cq_mesh(parts["xiao"]), mod["origin"], mod["R"]), (0.15, 0.15, 0.15))]
    lid_mesh = (apply(cq_mesh(parts["lid"]), mod["origin"], mod["R"]), LIDC)
    entries = strip_entries(mod)

    # ---- 3. finger parts ---------------------------------------------------------------
    built = {}
    for f in FINGERS:
        fb = fpm.make_finger(f, marks=False)          # as built: L = L_big + reserve
        built[f] = dict(L=fb["fp"]["L"], yb=fb["bridge_y"],
                        **{k: cq_mesh(fb[k]) for k in ("A", "B", "C", "D", "bridge", "f1", "f2")})
        # the bridge is a plain prism: add vertices along it so it can be drawn arched
        v, fcs = built[f]["bridge"].vertices, built[f]["bridge"].faces
        for _ in range(5):                       # 4x faces each pass; longest edge ~2 mm
            v, fcs = trimesh.remesh.subdivide(v, fcs)
        built[f]["bridge"] = trimesh.Trimesh(v, fcs, process=False)

    strip_built = {}

    def place_finger(f, M, hmesh):
        g = finger_lines(H, M, f)
        b = built[f]
        L = b["L"]
        free = b["yb"][1] - b["yb"][0]
        short = L - float(np.linalg.norm(g["f2"] - g["f1"]))     # bridge length taken up by the arch
        archH = fpm.bridge_bow(free, short, BRIDGE_ARCHES) if short > 0 else 0.0
        TA = frame(g["f1"], g["Lm"][1], g["Lm"][2])
        TB = frame(g["f1"], g["Lp"][1], g["Lp"][2])
        TC = frame(g["f2"], g["Lp"][1], g["Lp"][2])
        TD = frame(g["f2"], g["Li"][1], g["Li"][2])
        sh = (0, L, 0)
        out = [apply(b["A"], *TA), apply(b["B"], *TB), apply(b["C"], *TC, sh), apply(b["D"], *TD, sh),
               blend(b["bridge"], TB, TC, b["yb"][0], b["yb"][1], sh,
                     arch=(archH, BRIDGE_ARCHES, TB[1][:, 2]) if archH else None),
               blend(b["f1"], TA, TB, -fpm.FG, fpm.FG, (0, 0, 0)),
               blend(b["f2"], TC, TD, L - fpm.FG, L + fpm.FG, sh, sh)]
        a_back = TA[0] + TA[1] @ np.array([0, -fpm.A_BACK, 0])
        path = drape(hmesh, entries[f], a_back, n=40, lift=0.3)
        slen = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
        strip_built.setdefault(f, slen + STRIP_RESERVE)              # set in the rest pose
        sshort = strip_built[f] - slen
        sH = fpm.bridge_bow(strip_built[f], sshort, 1) if sshort > 0 else 0.0
        u = np.linspace(0, 1, len(path))
        path = path + np.outer(sH / 2 * (1 - np.cos(2 * np.pi * u)), [0, 0, 1.0])
        strip = ribbon(path, fpm.CONN_W, fpm.BRIDGE_T)
        g.update(bridge_slack=short, bridge_arch=archH, strip_slack=sshort, strip_arch=sH)
        return out, strip, g, slen

    # ---- 4. poses ----------------------------------------------------------------------
    rest_ref = {}
    table = {}
    scenes = {}
    for pname, pa in POSES.items():
        ang = {f: dict(base[f], **pa) for f in FINGERS}
        M = H.pose(ang)
        hmesh = hrest if pname == "rest" else H.mesh(M)
        items = [(hmesh, SKIN)] + mod_meshes
        tb = {}
        for f in FINGERS:
            bodies, strip, g, slen = place_finger(f, M, hmesh)
            items += [(m, TPU) for m in bodies] + [(strip, STRIP)]
            c = hm.CHAIN[f]
            dm = g["Lm"][1]
            s_A = float((g["f1"] - g["mcp"]) @ dm)            # f1 along the metacarpal, from the MCP
            s_B = float((g["f1"] - g["mcp"]) @ g["Lp"][1])     # f1 along the proximal phalanx
            s_C = float((g["f2"] - g["pip"]) @ g["Lp"][1])     # f2 along the proximal phalanx
            Lnow = float(np.linalg.norm(g["f2"] - g["f1"]))
            if pname == "rest":
                rest_ref[f] = dict(s_A=s_A, s_B=s_B, s_C=s_C, L=Lnow, strip=slen)
            r0 = rest_ref[f]
            # penetration of the holders into the skin (+ = inside the skin)
            pen = {}
            for k, m in zip("ABCD", bodies[:4]):
                sd = trimesh.proximity.signed_distance(hmesh, m.vertices[::3])
                pen[k] = float(sd.max())
            tb[f] = dict(mcp=g["th1"], pip=g["th2"],
                         A_slide=s_A - r0["s_A"],          # + = A must move toward the fingertip
                         B_slide=s_B - r0["s_B"],          # - = B moves back along the phalanx
                         C_slide=s_C - r0["s_C"],
                         bridge_change=Lnow - r0["L"],     # + = bridge must get longer
                         strip_change=slen - r0["strip"],
                         bridge_slack=g["bridge_slack"], bridge_arch=g["bridge_arch"],
                         strip_slack=g["strip_slack"], strip_arch=g["strip_arch"],
                         penetration=pen)
        table[pname] = tb
        scenes[pname] = items
        if pname in ("rest", "fist", "mcp90"):
            render(items + ([lid_mesh] if pname == "fist" else []),
                   os.path.join(OUT, f"fit_{pname}{SUFFIX}.png"), VIEWS,
                   f"Hand-model fit test - {pname}: long bridges arch up "
                   f"({BRIDGE_ARCHES} arch{'es' if BRIDGE_ARCHES > 1 else ''}); lid shown only in fist")
            sc = trimesh.Scene()
            for i, (m, rgb) in enumerate(items + [lid_mesh]):
                mm = m.copy()
                mm.visual.face_colors = (np.array(list(rgb) + [1.0]) * 255).astype(np.uint8)
                sc.add_geometry(mm, node_name=f"g{i}")
            sc.export(os.path.join(OUT, f"fit_{pname}{SUFFIX}.glb"))
    res["poses"] = table

    # neighbour distance at rest and in the fist
    res["neighbour_min_dist"] = {}
    for pname in ("rest", "fist"):
        ang = {f: dict(base[f], **POSES[pname]) for f in FINGERS}
        M = H.pose(ang)
        hm_ = hrest if pname == "rest" else H.mesh(M)
        meshes = {f: trimesh.util.concatenate(place_finger(f, M, hm_)[0]) for f in FINGERS}
        d = {}
        for a, b in zip(FINGERS, FINGERS[1:]):
            from scipy.spatial import cKDTree     # nearest vertices (meshes are dense)
            dist, _ = cKDTree(meshes[b].vertices).query(meshes[a].vertices)
            d[f"{a}-{b}"] = float(dist.min())
        res["neighbour_min_dist"][pname] = d

    with open(os.path.join(OUT, f"hand_fit{SUFFIX}.json"), "w") as fh:
        json.dump(res, fh, indent=1, default=float)
    print_summary(res)
    return res


def print_summary(r):
    print(r["model"])
    print(f"hand length (wrist joint -> middle tip joint) {r['hand_length_wrist_joint_to_tip_joint']:.1f}"
          f"   breadth at knuckles {r['breadth_at_knuckles']:.1f}")
    print("abduction added to match the photo fan:", {k: round(v, 1) for k, v in r["rest_abd_added"].items()})
    print("\nfinger   f1 model (x,y,z)        layout f1     L_rest  L_build L_small  h_MCP h_PIP  rest MCP/PIP")
    for f, m in r["fingers"].items():
        print(f"{f:7s} {str(m['f1']):24s} {str(m['layout_f1']):13s} {m['L_rest']:6.1f} {m['L_build']:7.1f} "
              f"{m['L_small']:7.1f} {m['h_mcp']:6.1f} {m['h_pip']:5.1f}  {m['rest_mcp']:5.1f}/{m['rest_pip']:5.1f}")
    print("thumb CMC", r["thumb_cmc"])
    print("module", {k: (round(v, 1) if isinstance(v, float) else v) for k, v in r["module"].items()})
    print(f"\npose     finger  MCP   PIP | A slide  B slide  C slide  bridge  strip | penetration A B C D"
          f" | bridge slack/arch ({BRIDGE_ARCHES})  strip slack/arch")
    for p, t in r["poses"].items():
        for f, v in t.items():
            pen = " ".join(f"{v['penetration'][k]:5.1f}" for k in "ABCD")
            print(f"{p:8s} {f:7s} {v['mcp']:5.0f} {v['pip']:5.0f} | {v['A_slide']:7.1f} {v['B_slide']:8.1f} "
                  f"{v['C_slide']:8.1f} {v['bridge_change']:7.1f} {v['strip_change']:6.1f} | {pen}"
                  f" | {v['bridge_slack']:6.1f} {v['bridge_arch']:5.1f}   {v['strip_slack']:6.1f} {v['strip_arch']:5.1f}")
    print("\nneighbour min distance", r["neighbour_min_dist"])


SUFFIX = ""

if __name__ == "__main__":
    import sys
    # python hand_fit.py        -> single free arch
    # python hand_fit.py 2      -> bridge held down in the middle: two arches
    if sys.argv[1:] == ["2"]:
        BRIDGE_ARCHES, SUFFIX = 2, "_2arch"
    main()
