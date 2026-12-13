"""
Thumb CMC: explore layouts that use only the simple 1-axis analog Hall sensors (OH49E).
Same model and assumptions as thumb_cmc_sim.py (point dipole, Earth field, slip).

Frame at the CMC centre: +Y along the metacarpal, +X toward the index (across the web
space), +Z dorsal.  Magnets ride on the metacarpal holder T1, sensors on the hand-fixed
holder TS.  A sensor is (position, sensitive axis); a TO-92S can be printed in three ways
in a flat part: branded face toward X or Y (standing, as in the fingers) or Z (lying flat).

For each layout a small grid search over the magnet distance from the CMC (r) and the
magnet-sensor gap picks the best "usable fraction": the share of the CMC range where the
noise AND the Earth-field error are <= 2 deg and no sensor exceeds its linear range.
Run:  python thumb_cmc_explore.py   -> table + out/thumb_cmc_explore.json
"""
import itertools
import json
import math
import os

import numpy as np

from thumb_cmc_sim import (M, HOLDER_H, THETA, PHI, SIGMA_HALL, SAT_HALL, EARTH,
                           SLIP_ALONG, SLIP_ACROSS, SLIP_ROLL, dipole, rot)

EX, EY, EZ = np.eye(3)
SENSOR_PITCH = 5.5         # centre spacing of neighbouring sensor pockets on TS (mm)
STEP = 2.5                 # grid step over the CMC range (deg)


# ---------------------------------------------------------------- layouts
def L_A(r, g):
    """Your idea: 2 magnets along the bone, 2 sensors straight across (all read X)."""
    r2 = r + 12
    mags = [((0, r, HOLDER_H), EX), ((0, r2, HOLDER_H), EX)]
    sens = [((g, r, HOLDER_H), EX), ((g, r2, HOLDER_H), EX)]
    return mags, sens


def L_D(r, g):
    """1 magnet, 2 sensors side by side along Y: one reads X (gap), one reads Z (lying flat)."""
    mags = [((0, r, HOLDER_H), EX)]
    sens = [((g, r - SENSOR_PITCH / 2, HOLDER_H), EX), ((g, r + SENSOR_PITCH / 2, HOLDER_H), EZ)]
    return mags, sens


def L_D2(r, g):
    """1 magnet, 2 X-reading sensors offset along Y either side of it (differential:
    in-plane rotation slides the magnet along Y past them)."""
    mags = [((0, r, HOLDER_H), EX)]
    sens = [((g, r - SENSOR_PITCH / 2, HOLDER_H), EX), ((g, r + SENSOR_PITCH / 2, HOLDER_H), EX)]
    return mags, sens


def L_E(r, g):
    """1 magnet, 3 sensors on TS reading X, Y and Z ('3-axis from three 1-axis sensors')."""
    mags = [((0, r, HOLDER_H), EX)]
    sens = [((g, r - SENSOR_PITCH, HOLDER_H), EY), ((g, r, HOLDER_H), EX),
            ((g, r + SENSOR_PITCH, HOLDER_H), EZ)]
    return mags, sens


def L_F(r, g):
    """1 magnet pointing ALONG the bone (moment +Y), 2 sensors at the side reading X and Z.
    Rotations tilt the moment, which the side sensors see first-order."""
    mags = [((0, r, HOLDER_H), EY)]
    sens = [((g, r - SENSOR_PITCH / 2, HOLDER_H), EX), ((g, r + SENSOR_PITCH / 2, HOLDER_H), EZ)]
    return mags, sens


def L_G(r, g):
    """2 magnets with OPPOSITE poles along the bone, 2 X-reading sensors, each between the
    magnets' positions (field gradient makes both rotations first-order)."""
    r2 = r + 8
    mags = [((0, r, HOLDER_H), EX), ((0, r2, HOLDER_H), -EX)]
    sens = [((g, r - 2.5, HOLDER_H), EX), ((g, r2 + 2.5, HOLDER_H), EX)]
    return mags, sens


LAYOUTS = {
    "A": ("2 magnets, 2 sensors straight across (your idea)", L_A),
    "D": ("1 magnet, 2 sensors: one reads X, one lies flat and reads Z", L_D),
    "D2": ("1 magnet, 2 X-sensors offset along the bone either side", L_D2),
    "E": ("1 magnet, 3 sensors reading X, Y, Z", L_E),
    "F": ("1 magnet along the bone, 2 side sensors reading X and Z", L_F),
    "G": ("2 opposite magnets, 2 sensors at the outer ends", L_G),
}


# ---------------------------------------------------------------- model
def read(lay, th, ph, slip=None):
    mags, sens = lay
    R = rot(th, ph)
    out = []
    for sp, sa in sens:
        B = np.zeros(3)
        for mp, md in mags:
            p, m = np.array(mp, float), np.array(md, float)
            if slip is not None:
                p, m = slip(p, m)
            B += dipole(M * (R @ m), np.array(sp, float) - R @ p)
        out.append(B @ np.array(sa, float))
    return np.array(out)


def slips():
    a = math.radians(SLIP_ROLL)
    Ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    return {"along": lambda p, m: (p + [0, SLIP_ALONG, 0], m),
            "across": lambda p, m: (p + [SLIP_ACROSS, 0, 0], m),
            "roll": lambda p, m: (Ry @ p, Ry @ m)}


def evaluate(lay, full=False):
    S = np.array([s[1] for s in lay[1]], float)
    ok, nt, npp, ea, sl, maxB = [], [], [], [], [], 0.0
    for th in np.arange(THETA[0], THETA[1] + 1e-9, STEP):
        for ph in np.arange(PHI[0], PHI[1] + 1e-9, STEP):
            B = read(lay, th, ph)
            maxB = max(maxB, float(np.abs(B).max()))
            h = 0.25
            J = np.stack([(read(lay, th + h, ph) - read(lay, th - h, ph)) / (2 * h),
                          (read(lay, th, ph + h) - read(lay, th, ph - h)) / (2 * h)], axis=1)
            Jp = np.linalg.pinv(J)
            cov = Jp @ Jp.T * SIGMA_HALL ** 2
            a, b = math.sqrt(cov[0, 0]), math.sqrt(cov[1, 1])
            e = float(np.linalg.svd(Jp @ S, compute_uv=False)[0] * EARTH)
            sat = np.abs(B).max() > SAT_HALL
            ok.append(a <= 2 and b <= 2 and e <= 2 and not sat)
            nt.append(a); npp.append(b); ea.append(e)
            if full:
                sl.append(max(float(np.linalg.norm(Jp @ (read(lay, th, ph, f) - B)))
                              for f in slips().values()))
    res = dict(usable=float(np.mean(ok)), maxB=maxB)
    if full:
        res.update(noise_theta=float(np.median(nt)), noise_phi=float(np.median(npp)),
                   earth=float(np.median(ea)), slip=float(np.median(sl)))
    return res


def search(fn):
    best = None
    for r, g in itertools.product((8, 12, 16, 20, 24), (6, 7, 8, 9, 10, 12)):
        u = evaluate(fn(r, g))["usable"]
        if best is None or u > best[0]:
            best = (u, r, g)
    return best


if __name__ == "__main__":
    out = {}
    print(f"{'layout':6s} {'usable':>7s} {'r':>4s} {'gap':>4s} {'maxB':>6s} {'noise th/ph':>12s} "
          f"{'earth':>6s} {'slip':>5s}  description")
    for k, (desc, fn) in LAYOUTS.items():
        u, r, g = search(fn)
        res = evaluate(fn(r, g), full=True)
        out[k] = dict(description=desc, r=r, gap=g, sensors=len(fn(r, g)[1]),
                      magnets=len(fn(r, g)[0]), **res)
        print(f"{k:6s} {res['usable']:7.0%} {r:4.0f} {g:4.0f} {res['maxB']:6.0f} "
              f"{res['noise_theta']:5.1f}/{res['noise_phi']:4.1f}  {res['earth']:6.1f} "
              f"{res['slip']:5.1f}  {desc}")
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "out", "thumb_cmc_explore.json"), "w") as fh:
        json.dump(out, fh, indent=1)
