"""Tendon vs linkage: rotate a 54 mm ball about the palm axis, palm down, with the same three-phase gait search.
Realistic contact: pads mu 0.9, 3 mm spin-friction radius (the first study used 20 mm). The best gaits are then re-run under changes they were not tuned for."""
import json, time, itertools, numpy as np, mujoco
from multiprocessing import Pool
from hand import *
N = np.array([0, 0, -1.])
def wave(x, s, a, b):
    if x < s: return a
    y = (x - s) / (1 - s); r = .2
    return a + (b - a) * y / r if y < r else (b + (a - b) * (y - 1 + r) / r if y > 1 - r else b)
def run(drive, p, T=12., seed=0, lat=0, **k):
    h = Hand(drive, **{**dict(tau=.4375 if drive == "L" else .35 * .916), **k}); m, d = h.m, h.d
    if h.grasp(p["hold"]) > .02: return dict(rate=0., tilt=90., drop=True)
    d.qpos[h.oq:h.oq + 2] += np.random.default_rng(seed).uniform(-.001, .001, 2); mujoco.mj_forward(m, d)
    q0 = d.xquat[h.o].copy(); qi = np.zeros(4); mujoco.mju_negQuat(qi, q0); p0 = d.xpos[h.o].copy(); tw = prev = 0.; tl = []; buf = []
    for c in range(int(T / .05)):
        t = c * .05; u = [wave(((t / p["T"]) + p["mir"] * i / 3) % 1., p["s"], p["hold"], p["sw"]) for i in range(3)]; buf.append(u); h.cmd(buf[max(0, c - lat)])
        for _ in range(25): mujoco.mj_step(m, d)
        q = np.zeros(4); mujoco.mju_mulQuat(q, d.xquat[h.o], qi); a = 2 * np.arctan2(q[1:] @ N, q[0]); tw += (a - prev + np.pi) % (2 * np.pi) - np.pi; prev = a
        R = np.zeros(9); mujoco.mju_quat2Mat(R, q); tl.append(np.degrees(np.arccos(np.clip(N @ R.reshape(3, 3) @ N, -1, 1))))
        if np.linalg.norm(d.xpos[h.o] - p0) > .03: return dict(rate=tw / (t + .05), tilt=float(np.percentile(tl, 95)), drop=True)
    return dict(rate=float(tw / T), tilt=float(np.percentile(tl, 95)), drop=False)
def grid(d):                                       # same number of gaits for each drive (144). L: angle targets just past contact; T: cord tension
    H, S = ((.235, .255, .28, .32), (0., .10, .17)) if d == "L" else ((.4, .6, .8, 1.), (0., .2, .35))
    return [dict(T=T, s=s, hold=a, sw=b, mir=1, z=z) for T in (.6, 1., 1.6) for s in (.6, .7) for a in H for b in S for z in (66., 78.)]
def j1(a):
    d, p = a; v = [run(d, p, objz=p["z"], seed=s) for s in (0, 1)]
    return d, p, dict(rate=float(np.mean([x["rate"] for x in v])), tilt=float(max(x["tilt"] for x in v)), drop=any(x["drop"] for x in v))
PERT = {"nominal": {}, "grip mu 0.7": dict(mu=.7), "grip mu 1.1": dict(mu=1.1), "ball 48 mm": dict(obj=("sphere", .024)), "ball 60 mm": dict(obj=("sphere", .030)), "110 g": dict(mass=.11), "delay 50 ms": dict(lat=1), "spin 5 mm": dict(tors=.005)}
def j2(a): d, p, n, s = a; return d, n, run(d, p, seed=s, objz=p["z"], **PERT[n])
if __name__ == "__main__":
    t = time.time(); out = {}
    with Pool(7) as P:
        R = P.map(j1, [(d, p) for d in "LT" for p in grid(d)], chunksize=2)
        for d in "LT":
            r = [x for x in R if x[0] == d]; ok = [x for x in r if not x[2]["drop"] and x[2]["tilt"] < 20]; al = [x for x in r if not x[2]["drop"]]
            b = max(ok or al or r, key=lambda x: abs(x[2]["rate"])); out[d] = dict(best=b[1], res=b[2], kept=len(al), steady=len(ok), n=len(r)); print(d, out[d], flush=True)
        Q = P.map(j2, [(d, out[d]["best"], n, s) for d in "LT" for n in PERT for s in (0, 1, 2)], chunksize=2)
    for d in "LT":
        for n in PERT:
            v = [q[2] for q in Q if q[0] == d and q[1] == n]; out[d][n] = dict(rate=float(np.mean([x["rate"] for x in v])), tilt=float(np.mean([x["tilt"] for x in v])), drops=sum(x["drop"] for x in v)); print(d, f"{n:14}", {k: round(x, 2) for k, x in out[d][n].items()})
    json.dump(out, open("compare_gait.json", "w"), indent=1); print("time", round(time.time() - t))
