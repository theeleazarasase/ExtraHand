"""First-pass feasibility check: which hand layouts and actuation cartridges
can rotate an object continuously about the palm normal with the palm down?

Two necessary conditions, both quasi-static:
  1. Hold graph (friction): for every digit, the remaining digits must be able
     to hold the object against gravity on their own, so that digit can be
     released and relocated. Checked with a friction-cone LP on a sphere.
  2. Actuation (kinematics): in every release phase, the cartridge must let the
     holders drive a common rotation (drive), let the released digit move its
     swivel back while the holders stay put (reset), and let it open its
     flexion while the holders keep their tension (release).

Model: planar finger bases on a circle of radius B, object a sphere of radius
R centred under the palm, swivel about the palm normal, flexion kept passively
in contact by tendon tension. Rigid contacts, no rolling. This is a screening
model, not a proof; see docs/research-pipeline.md.

Run: python3 analysis/gait_feasibility.py
"""

import itertools

import numpy as np
from scipy.optimize import linprog

B = 32.0             # finger base radius on the palm, mm
R = 27.0             # object radius, mm (54 mm tangerine)
SWIVEL = 40.0        # swivel range, +/- deg
N_MAX = 10.0         # max normal force per contact, in units of object weight
MU_PAD = {"silicone": 1.0, "bare PETG": 0.35}
CONTACT_MODELS = {   # name: kwargs for holds(); torsion ~ pad contact radius, mm
    "hard point": dict(),
    "soft pad 3 mm": dict(torsion=3.0),
    "soft pad 6 mm": dict(torsion=6.0),
}
VERDICT_MODEL = "soft pad 3 mm"

LAYOUTS = {
    # name: base angles in deg, digit 0 is the "thumb" where there is one
    "radial-3 (extraHand)": [0, 120, 240],
    "opposed-3 (thumb, Model O/Barrett-like)": [0, 150, 210],
    "thumb+3 (Allegro/LEAP-like, 4 digits)": [0, 135, 180, 225],
}


# ---------------------------------------------------------------- geometry
def contact_angle(theta_deg, psi_deg):
    """Polar angle (deg) of the fingertip contact on the object's equator."""
    th, psi = np.radians(theta_deg), np.radians(psi_deg)
    d = B * np.cos(psi) - np.sqrt(R**2 - (B * np.sin(psi)) ** 2)
    e_r = np.array([np.cos(th), np.sin(th)])
    e_t = np.array([-np.sin(th), np.cos(th)])
    tip = B * e_r - d * (np.cos(psi) * e_r + np.sin(psi) * e_t)
    return np.degrees(np.arctan2(tip[1], tip[0]))


def tangential_gain(theta_deg, psi_deg=0.0, h=1e-3):
    """Fingertip tangential speed per unit swivel rate (mm/rad) at contact."""
    a = contact_angle(theta_deg, psi_deg + h) - contact_angle(theta_deg, psi_deg - h)
    return R * np.radians(a) / np.radians(2 * h)


# ---------------------------------------------------------------- friction
def holds(angles_deg, mu, lat_deg=0.0, torsion=0.0, n_facets=8):
    """Can contacts at these equator angles hold the sphere palm-down?

    lat_deg > 0 puts the contacts below the equator (fingers wrap under).
    torsion is the soft-pad torsional friction length in mm (0 = hard point).
    Friction cones are inscribed n-gons and the spin moment draws on its own
    share of the normal force, so the answer is conservative.

    (A palm contact does not help here: the palm can only push down, which
    adds to gravity's moment about the line through two fingertips.)
    """
    lat = np.radians(lat_deg)
    cols_f, cols_t = [], []
    for a in np.radians(angles_deg):
        p = R * np.array([np.cos(lat) * np.cos(a), np.cos(lat) * np.sin(a), -np.sin(lat)])
        n = -p / R
        t1 = np.array([-np.sin(a), np.cos(a), 0.0])
        t2 = np.cross(n, t1)
        # cone generators: n + mu*cos(pi/k)*(cos t1 + sin t2)
        for k in range(n_facets):
            g = n + mu * np.cos(np.pi / n_facets) * (
                np.cos(2 * np.pi * k / n_facets) * t1 + np.sin(2 * np.pi * k / n_facets) * t2)
            cols_f.append(g)
            cols_t.append(np.cross(p, g))
        if torsion > 0:  # soft finger: spin moment about the normal
            for sgn in (1, -1):
                cols_f.append(n)
                cols_t.append(np.cross(p, n) + sgn * mu * torsion * n)
    A_eq = np.vstack([np.array(cols_f).T, np.array(cols_t).T])
    b_eq = np.array([0, 0, 1.0, 0, 0, 0])  # contacts cancel weight (mg = 1, down)
    # normal force per contact = sum of its generator weights <= N_MAX
    # a contact's normal force is the sum of its generator weights
    m = len(angles_deg)
    per = n_facets + (2 if torsion > 0 else 0)
    A_ub = np.zeros((m, m * per))
    for i in range(m):
        A_ub[i, i * per:(i + 1) * per] = 1.0
    res = linprog(np.zeros(m * per), A_ub=A_ub, b_ub=np.full(m, N_MAX),
                  A_eq=A_eq, b_eq=b_eq, bounds=(0, None), method="highs")
    return res.status == 0


def min_mu(angles_deg, **kw):
    lo, hi = 0.0, 5.0
    if not holds(angles_deg, hi, **kw):
        return np.inf
    for _ in range(14):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if holds(angles_deg, mid, **kw) else (mid, hi)
    return hi


def best_hold_mu(bases, holders, swivel, steps=5, **kw):
    """Smallest mu over swivel choices (holders may swivel to spread out)."""
    psis = np.linspace(-swivel, swivel, steps) if swivel > 0 else [0.0]
    best = np.inf
    for combo in itertools.product(psis, repeat=len(holders)):
        ang = [contact_angle(bases[h], p) for h, p in zip(holders, combo)]
        best = min(best, min_mu(ang, **kw))
    return best


# ---------------------------------------------------------------- actuation
def cartridges(n_digits, layout):
    """Actuation cartridges as (swivel coupling S_s, flexion tension coupling S_f).

    Rows are digits, columns are motors. A zero swivel row means locked.
    """
    I = np.eye(n_digits)
    one = np.ones((n_digits, 1))
    if layout.startswith("radial"):
        ring = one                                  # ring gear: all same direction
    else:
        ring = np.zeros((n_digits, 1))              # thumb (digit 0) locked
        fingers = list(range(1, n_digits))
        for j, f in enumerate(fingers):             # Model O style mirror spread
            ring[f, 0] = 1.0 if j < len(fingers) / 2 else -1.0
            if len(fingers) % 2 and j == len(fingers) // 2:
                ring[f, 0] = 0.0
    locked = np.zeros((n_digits, 0))
    n = n_digits
    return {
        f"A{2*n} full":                      (I, I),
        f"A{n+1} coupled swivel":            (ring, I),
        f"A{n} swivel locked":               (locked, I),
        "A2 whiffletree + coupled swivel":   (ring, one),
        "A1 whiffletree, locked":            (locked, one),
    }


def in_range(S, target, tol=1e-6):
    if S.shape[1] == 0:
        return np.allclose(target, 0)
    x, *_ = np.linalg.lstsq(S, target, rcond=None)
    return np.allclose(S @ x, target, atol=tol)


def phase_ok(bases, S_s, S_f, released):
    holders = [i for i in range(len(bases)) if i != released]
    k = np.array([tangential_gain(bases[h]) for h in holders])
    # drive: holders' swivel rates must give the same tangential speed (rigid
    # rotation); the released digit's swivel is free, so drop its row.
    target = 1.0 / k
    drive = in_range(S_s[holders], target) if S_s.shape[1] else False
    if not drive and S_s.shape[1]:
        # allow any common nonzero rotation rate
        drive = in_range(S_s[holders], -target)
    # reset: released swivel moves while holders' swivels stay still
    if S_s.shape[1]:
        null = np.linalg.svd(S_s[holders])[2][np.linalg.matrix_rank(S_s[holders]):]
        reset = any(abs(S_s[released] @ v) > 1e-9 for v in null) if len(null) else False
    else:
        reset = False
    # release: released digit's tension can differ from holders'
    rel = np.linalg.matrix_rank(S_f) > np.linalg.matrix_rank(S_f[holders]) or \
        np.linalg.matrix_rank(np.vstack([S_f[holders], S_f[released]])) > np.linalg.matrix_rank(S_f[holders])
    return drive, reset, rel


def main():
    print(f"Sphere R={R} mm, bases on r={B} mm, swivel +/-{SWIVEL} deg, "
          f"max squeeze {N_MAX} x weight\n")
    print("Contact travel per digit from swivel alone: "
          f"{contact_angle(0, SWIVEL) - contact_angle(0, -SWIVEL):+.1f} deg of object angle\n")

    print("1) HOLD GRAPH: min pad friction coefficient for the other digits to "
          "hold the object when one digit is released (equator contacts, best swivel)")
    print("   " + " " * 26 + "".join(f"{m:>24s}" for m in CONTACT_MODELS))
    hold_mu = {}
    for name, bases in LAYOUTS.items():
        print(f"  {name}")
        worst = {m: 0.0 for m in CONTACT_MODELS}
        for r in range(len(bases)):
            holders = [i for i in range(len(bases)) if i != r]
            row = []
            for m, kw in CONTACT_MODELS.items():
                mu = best_hold_mu(bases, holders, SWIVEL, **kw)
                worst[m] = max(worst[m], mu)
                row.append(mu)
            tag = "thumb" if (r == 0 and not name.startswith("radial")) else f"digit {r}"
            print(f"    release {tag:8s}" + " " * 12 + "".join(f"{v:24.2f}" for v in row))
        hold_mu[name] = worst[VERDICT_MODEL]

    print(f"\n2) ACTUATION + VERDICT (hold uses {VERDICT_MODEL})")
    for name, bases in LAYOUTS.items():
        print(f"  {name}")
        for cname, (S_s, S_f) in cartridges(len(bases), name).items():
            phases = [phase_ok(bases, S_s, S_f, r) for r in range(len(bases))]
            drive_any = any(p[0] for p in phases)
            act_all = all(all(p) for p in phases)
            verdicts = []
            for pad, mu in MU_PAD.items():
                if act_all and hold_mu[name] <= mu:
                    v = "CONTINUOUS"
                elif drive_any:
                    v = "bounded"
                else:
                    v = "none"
                verdicts.append(f"{pad}: {v}")
            flags = "".join("D" if p[0] else "-" for p in phases) + " " + \
                    "".join("R" if p[1] else "-" for p in phases) + " " + \
                    "".join("L" if p[2] else "-" for p in phases)
            print(f"    {cname:34s} drive/reset/release per phase [{flags}]  "
                  + " | ".join(verdicts))


if __name__ == "__main__":
    main()
