"""Can the hand turn a 54 mm ball without dropping it? Random search, then refinement, then unseen conditions.
Each cycle: set A holds and moves, set B takes over, A opens and resets, A takes over again. Net turn is measured about any axis."""
import json, sys, time, numpy as np, mujoco
from multiprocessing import Pool
from hand4 import *
NP = 9
def ramp(x, a, b): return float(np.clip((x - a) / max(b - a, 1e-6), 0, 1))
def pose(kind, p, ph):                                    # -> finger targets, twist
    g, gb, op, a, b, tw, T, ov, z = p; n = len(ANG[kind])
    # A holds for ph 0..0.45 and sweeps; B closes 0.45..0.55; A opens, resets 0.55..0.9; A closes; B opens
    sweep = -1 + 2 * ramp(ph, .08, .45) if ph < .6 else 1 - 2 * ramp(ph, .62, .85)
    Aopen = ramp(ph, .53, .62) - ramp(ph, .85, .93); Bopen = 1 - ramp(ph, .43 - ov, .52 - ov) + ramp(ph, .95, 1.0)
    if ph < .04: Bopen = max(Bopen, 0)
    if n == 4: u = [g - Aopen * op + a * sweep, gb - Bopen * op + b * sweep, g - Aopen * op - a * sweep, gb - Bopen * op - b * sweep]
    else:                                                 # three fingers: 0 and 1 are A, 2 is the helper, all with their own bias
        u = [g - Aopen * op + a * sweep, g - Aopen * op - a * sweep, gb - Bopen * op * .5 + b * sweep]
    return u, tw * sweep
def run(kind, p, cycles=6, seed=0, **k):
    h = Hand4(kind, objz=p[8], **{**dict(mu=.9, tors=.003), **k}); m, d = h.m, h.d; g = p[0]
    if h.grasp(np.full(h.n, g), -p[5] if kind == "4T" else 0.) > .012: return 0., 1, 0.
    rng = np.random.default_rng(seed); d.qpos[h.oq:h.oq + 2] += rng.uniform(-.001, .001, 2); mujoco.mj_forward(m, d)
    p0 = d.xpos[h.o].copy(); R0 = d.xmat[h.o].reshape(3, 3).copy(); Rs = [R0]; N = max(20, int(p[6] / .02)); tot = np.zeros(3); per = []
    for c in range(cycles):
        s0 = tot.copy()
        for i in range(N):
            u, tw = pose(kind, p, i / N); h.cmd(u, tw)
            for _ in range(10): mujoco.mj_step(m, d)
            R = d.xmat[h.o].reshape(3, 3).copy(); D = R @ Rs[-1].T; q = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / 2; tot = tot + q; Rs = [R]
            if np.linalg.norm(d.xpos[h.o] - p0) > .02: return float(np.linalg.norm(tot)), 1, 0.
        per.append(tot - s0)
    per = np.array(per[1:]); mean = per.mean(0); ax = mean / (np.linalg.norm(mean) + 1e-9)
    return float(np.degrees(np.linalg.norm(mean))), 0, float(np.degrees(per @ ax).min())     # deg per cycle, dropped, worst cycle
LO = np.array([.22, .22, .05, 0., 0., 0., .8, 0., 60.]); HI = np.array([.38, .38, .25, .12, .12, .45, 2.4, .06, 82.])
def j(a): k, p, s, kw = a; return run(k, p, seed=s, **kw)
def score(r): return -1. if r[1] else r[2]
PERT = {"nominal": {}, "grip 0.7": dict(mu=.7), "grip 1.1": dict(mu=1.1), "ball 48 mm": dict(obj=("sphere", .024)), "ball 60 mm": dict(obj=("sphere", .030)), "110 g": dict(mass=.11), "spin 5 mm": dict(tors=.005)}
if __name__ == "__main__":
    t = time.time(); out = {}; KS = sys.argv[1:] or ["3", "4", "4T"]
    with Pool(2) as P:
        for k in KS:
            rng = np.random.default_rng(1); X = rng.uniform(LO, HI, (900, NP)); Y = np.array([score(r) for r in P.map(j, [(k, x, 0, {}) for x in X], chunksize=8)]); kept = int((Y > -1).sum())
            for g in range(5):                             # refine around the best 25
                E = X[np.argsort(-Y)[:25]]; Z = np.clip(E[rng.integers(0, 25, 240)] + rng.normal(0, .10 / (1 + g * .6), (240, NP)) * (HI - LO), LO, HI)
                q = P.map(j, [(k, x, s, {}) for x in Z for s in (0, 1)], chunksize=8); X = np.vstack([X, Z]); Y = np.append(Y, [min(score(q[2 * i]), score(q[2 * i + 1])) for i in range(240)])
            top = X[np.argsort(-Y)[:12]]; q = P.map(j, [(k, x, s, kw) for x in top for kw in PERT.values() for s in (2, 3, 4)], chunksize=4); S = np.array([score(r) for r in q]).reshape(12, len(PERT), 3); b = int(np.argmax((S > 0).sum((1, 2)) + S.clip(0).mean((1, 2)) / 100))
            out[k] = dict(kept=kept, best=float(Y.max()), pick=top[b].tolist(), rows={n: S[b, i].round(1).tolist() for i, n in enumerate(PERT)})
            print(k, "random gaits that kept the ball", kept, "/ 900; best worst-cycle turn", round(Y.max(), 1), "deg; robust pick turns forward in", int((S[b] > 0).sum()), "/", S[b].size, "unseen runs, keeps ball in", int((S[b] > -1).sum()), " s per cycle", round(top[b][6], 2)); print("   ", out[k]["rows"], round(time.time() - t), "s", flush=True)
    json.dump(out, open(f"gait_{'_'.join(KS)}.json", "w"), indent=1)
