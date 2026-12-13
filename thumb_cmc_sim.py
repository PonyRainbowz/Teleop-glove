"""
Thumb CMC (2-DOF base joint) sensing estimate - point-dipole magnet model.

Local frame at the CMC rotation centre:
    +Y along the thumb metacarpal (distal), +X toward the index finger (across the web
    space), +Z dorsal (up, away from the palm).
Two rotations of the metacarpal about the CMC centre:
    theta: radial abduction, in the plane of the hand, about Z   (+ = away from the index)
    phi:   palmar abduction, out of the plane of the hand, about X (+ = toward the palm)
Magnets ride on a holder strapped dorsally on the metacarpal (moving with the bone);
sensors sit on a holder fixed to the hand (electronics box side), across the web space.

All numbers are ESTIMATES (see the PARAMETERS block); the point is to compare layouts.
Run:  python thumb_cmc_sim.py   -> prints a table and writes out/thumb_cmc_sim.json
"""
import json
import math
import os

import numpy as np

# ---------------- PARAMETERS ----------------
BR = 1.3                   # magnet remanence (T), N42-ish
MAG_D, MAG_L = 3.0, 2.0    # mm
M = BR * math.pi * (MAG_D / 2) ** 2 * MAG_L * 1e-9 / (4e-7 * math.pi)   # A m^2
HOLDER_H = 10.0            # magnet centre above the CMC rotation axis (bone radius + skin + holder)
THETA = (-10.0, 30.0)      # radial abduction range used (deg)
PHI = (-10.0, 35.0)        # palmar abduction range used (deg)
SIGMA_HALL = 1.0           # single-axis analog Hall (OH49E) + 12-bit ADC, noise (G, 1 sigma)
SAT_HALL = 1000.0          # OH49E linear range (G), approx.
SIGMA_3D = 0.3             # 3-axis I2C Hall (e.g. TMAG5273) noise (G)
SAT_3D = 800.0             # its +-80 mT range (G)
EARTH = 0.5                # Earth field (G), worst direction
SLIP_ALONG = 1.5           # holder slides along the bone (mm)
SLIP_ACROSS = 1.0          # holder slides across the bone, toward the index (mm)
SLIP_ROLL = 5.0            # holder rolls about the bone axis (deg)
# "usable" = noise and Earth-field error both <= 2 deg at that pose
GAP = 7.0                  # magnet centre -> sensor centre at rest (mm)
DZ = 2.5                   # vertical offset of the sensors in layout B (mm)


def dipole(m_vec, r_mm):
    """Field in gauss at offset r (mm) from a dipole m (A m^2)."""
    r = np.asarray(r_mm, float) * 1e-3
    d = np.linalg.norm(r)
    rh = r / d
    return 1e-7 * (3 * rh * (m_vec @ rh) - m_vec) / d ** 3 * 1e4


def rot(theta, phi):
    t, p = math.radians(theta), math.radians(phi)
    Rz = np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
    # +theta must move the distal bone (+Y) toward -X (away from the index): rotate about +Z
    Rx = np.array([[1, 0, 0], [0, math.cos(p), math.sin(p)], [0, -math.sin(p), math.cos(p)]])
    # +phi moves +Y toward -Z (palmar)
    return Rz @ Rx


def layout(name):
    """Return magnets [(pos_on_bone, moment_dir_on_bone)], sensors [(pos_fixed, axes)]."""
    ex = np.array([1.0, 0, 0])
    if name in ("A", "B"):
        mags = [(np.array([0.0, r, HOLDER_H]), ex) for r in (14.0, 26.0)]
        dz = (0.0, 0.0) if name == "A" else (+DZ, -DZ)
        sens = [(np.array([GAP, r, HOLDER_H + z]), [ex]) for r, z in zip((14.0, 26.0), dz)]
        return mags, sens, SIGMA_HALL, SAT_HALL
    if name == "C":   # one magnet, one 3-axis sensor
        mags = [(np.array([0.0, 20.0, HOLDER_H]), ex)]
        sens = [(np.array([GAP, 20.0, HOLDER_H]), [ex, np.array([0, 1.0, 0]), np.array([0, 0, 1.0])])]
        return mags, sens, SIGMA_3D, SAT_3D
    raise ValueError(name)


def readings(name, theta, phi, slip=None):
    mags, sens, _, _ = layout(name)
    R = rot(theta, phi)
    out = []
    for sp, axes in sens:
        B = np.zeros(3)
        for mp, md in mags:
            p, mvec = mp.copy(), md.copy()
            if slip is not None:            # holder moves on the bone (in bone frame)
                p, mvec = slip(p, mvec)
            B += dipole(M * (R @ mvec), sp - R @ p)
        out += [B @ a for a in axes]
    return np.array(out)


def axes_matrix(name):
    _, sens, _, _ = layout(name)
    return np.array([a for _, axes in sens for a in axes])


def jac(name, th, ph, h=0.25):
    J = np.zeros((len(readings(name, th, ph)), 2))
    J[:, 0] = (readings(name, th + h, ph) - readings(name, th - h, ph)) / (2 * h)
    J[:, 1] = (readings(name, th, ph + h) - readings(name, th, ph - h)) / (2 * h)
    return J


def slips():
    def along(p, m):
        return p + np.array([0, SLIP_ALONG, 0]), m

    def across(p, m):
        return p + np.array([SLIP_ACROSS, 0, 0]), m

    def roll(p, m):
        a = math.radians(SLIP_ROLL)
        Ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
        return Ry @ p, Ry @ m
    return {"along": along, "across": across, "roll": roll}


def evaluate(name):
    _, _, sig, sat = layout(name)
    S = axes_matrix(name)
    res = dict(noise_theta=[], noise_phi=[], earth=[], cond=[], maxB=0.0, minSens=[],
               slip={k: [] for k in slips()})
    for th in np.arange(THETA[0], THETA[1] + 1e-9, 2.5):
        for ph in np.arange(PHI[0], PHI[1] + 1e-9, 2.5):
            B = readings(name, th, ph)
            res["maxB"] = max(res["maxB"], float(np.abs(B).max()))
            J = jac(name, th, ph)
            U, s, Vt = np.linalg.svd(J, full_matrices=False)
            res["cond"].append(s[0] / max(s[1], 1e-12))
            res["minSens"].append(s[1])                          # G per deg, weakest direction
            Jp = np.linalg.pinv(J)
            cov = Jp @ Jp.T * sig ** 2
            res["noise_theta"].append(math.sqrt(cov[0, 0]))
            res["noise_phi"].append(math.sqrt(cov[1, 1]))
            res["earth"].append(float(np.linalg.svd(Jp @ S, compute_uv=False)[0] * EARTH))
            for k, f in slips().items():
                dB = readings(name, th, ph, f) - B
                res["slip"][k].append(float(np.linalg.norm(Jp @ dB)))
    q = lambda v: (float(np.median(v)), float(np.max(v)))
    ok = [(a <= 2 and b <= 2 and e <= 2) for a, b, e in zip(res["noise_theta"], res["noise_phi"], res["earth"])]
    return dict(usable_fraction=float(np.mean(ok)),
        noise_theta_deg=q(res["noise_theta"]), noise_phi_deg=q(res["noise_phi"]),
        earth_err_deg=q(res["earth"]), weakest_sens_G_per_deg=(float(np.median(res["minSens"])),
                                                              float(np.min(res["minSens"]))),
        cond=q(res["cond"]), max_field_G=res["maxB"], saturates=res["maxB"] > sat,
        slip_err_deg={k: q(v) for k, v in res["slip"].items()})


if __name__ == "__main__":
    names = {"A": "2 magnets on the bone, 2 single-axis sensors straight across",
             "B": "as A, sensors offset +-2.5 mm up/down",
             "C": "1 magnet, 1 three-axis sensor"}
    out = {}
    for n, d in names.items():
        r = evaluate(n)
        out[n] = dict(description=d, **r)
        print(f"\n{n}: {d}")
        for k, v in r.items():
            print(f"   {k}: {v}")
    here = os.path.dirname(os.path.abspath(__file__))
    os.makedirs(os.path.join(here, "out"), exist_ok=True)
    with open(os.path.join(here, "out", "thumb_cmc_sim.json"), "w") as fh:
        json.dump(out, fh, indent=1)
