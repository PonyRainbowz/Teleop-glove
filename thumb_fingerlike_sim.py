"""
Finger-style base joint for the thumb CMC (or the wrist): the base-knuckle layout of the
fingers - 2 sensors in A, 2 magnets with opposite poles in B, a flexure between them -
evaluated with the same point-dipole model as thumb_cmc_sim.py.

Frame at the flexure centre (mid-plane): +Y toward the moving holder B, +X across, +Z up.
  flex  : rotation about X  (+ = B tips down, toward the palm)
  splay : rotation about Z  (abduction)
Reference case: the fingers' own base knuckle (flex 0..90, splay +-15), which the
magnetic simulation behind the original spec was done for.
Run:  python thumb_fingerlike_sim.py
"""
import json
import math
import os

import numpy as np

from thumb_cmc_sim import M, SIGMA_HALL, SAT_HALL, EARTH, dipole, rot

EX, EY, EZ = np.eye(3)
SEP, A_, B_, H_ = 4.75, 2.5, 2.6, 2.0   # finger base-knuckle geometry (spec section 4)


def layout(sep=SEP, a=A_, b=B_, h=H_):
    mags = [((-sep / 2, b, h), -EY), ((sep / 2, b, h), EY)]      # opposite poles toward A
    sens = [((-sep / 2, -a, h), EY), ((sep / 2, -a, h), EY)]
    return mags, sens


def read(lay, splay, flex, slip=None):
    mags, sens = lay
    R = rot(splay, flex)
    out = []
    for sp, sa in sens:
        Bv = np.zeros(3)
        for mp, md in mags:
            p, m = np.array(mp, float), np.array(md, float)
            if slip is not None:
                p = p + slip
            Bv += dipole(M * (R @ m), np.array(sp, float) - R @ p)
        out.append(Bv @ sa)
    return np.array(out)


def evaluate(lay, splay_rng, flex_rng, step=2.5, limit=2.0):
    S = np.array([s[1] for s in lay[1]], float)
    ok, nf, ns, ea, sl, maxB = [], [], [], [], [], 0.0
    for sp in np.arange(splay_rng[0], splay_rng[1] + 1e-9, step):
        for fl in np.arange(flex_rng[0], flex_rng[1] + 1e-9, step):
            Bv = read(lay, sp, fl)
            maxB = max(maxB, float(np.abs(Bv).max()))
            hh = 0.25
            J = np.stack([(read(lay, sp + hh, fl) - read(lay, sp - hh, fl)) / (2 * hh),
                          (read(lay, sp, fl + hh) - read(lay, sp, fl - hh)) / (2 * hh)], axis=1)
            Jp = np.linalg.pinv(J)
            cov = Jp @ Jp.T * SIGMA_HALL ** 2
            s_, f_ = math.sqrt(cov[0, 0]), math.sqrt(cov[1, 1])
            e = float(np.linalg.svd(Jp @ S, compute_uv=False)[0] * EARTH)
            ok.append(s_ <= limit and f_ <= limit and e <= limit and np.abs(Bv).max() <= SAT_HALL)
            ns.append(s_); nf.append(f_); ea.append(e)
            # the flexure stretches 0.3 mm (A-B distance changes): with a flexure the holders
            # sliding on the skin does not change the reading, but flexure stretch does
            sl.append(float(np.linalg.norm(Jp @ (read(lay, sp, fl, np.array([0, 0.3, 0])) - Bv))))
    return dict(usable=float(np.mean(ok)), noise_splay=float(np.median(ns)),
                noise_flex=float(np.median(nf)), earth=float(np.median(ea)),
                stretch_0p3mm_deg=float(np.median(sl)), maxB=maxB)


CASES = {
    "finger base knuckle (reference)": dict(splay=(-15, 15), flex=(-15, 90)),
    "thumb CMC, finger layout, +-22 abd / +-25 flex": dict(splay=(-22, 22), flex=(-25, 25)),
    "wrist, finger layout, rad/uln -20..+30 / flex +-60": dict(splay=(-20, 30), flex=(-60, 60)),
}

if __name__ == "__main__":
    out = {}
    for name, c in CASES.items():
        r = evaluate(layout(), c["splay"], c["flex"])
        out[name] = dict(**c, **r)
        print(f"{name:52s} usable {r['usable']:4.0%}  noise splay/flex {r['noise_splay']:.2f}/"
              f"{r['noise_flex']:.2f} deg  earth {r['earth']:.2f}  flexure stretch 0.3 mm -> {r['stretch_0p3mm_deg']:.1f}  "
              f"maxB {r['maxB']:.0f} G")
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "out", "thumb_fingerlike_sim.json"), "w") as fh:
        json.dump(out, fh, indent=1)
