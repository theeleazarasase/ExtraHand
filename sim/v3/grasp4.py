"""Hold, pull-out and sideways push for 3 and 4 fingers, then again with one cartridge missing."""
import json, time, sys, numpy as np, mujoco
from multiprocessing import Pool
from hand4 import *
from compare_grasp import OBJ, pull
def job(a):
    k, n, z, dead = a; h = Hand4(k, dead=dead, objz=z, mu=.6, mass=.075, **OBJ[n]); full = np.ones(h.n)
    if h.grasp(full) > .03: return k, n, z, dead, 0, 0., 99.
    fp = pull(h, (0, 0, -1), rate=16.); g = 0.
    for ax in ((1, 0, 0), (0, 1, 0)):
        h.grasp(full); p = h.d.xpos[h.o].copy(); h.d.xfrc_applied[h.o, :3] = 2. * np.array(ax)
        for _ in range(300): mujoco.mj_step(h.m, h.d)
        g = max(g, 1000 * float(np.linalg.norm(h.d.xpos[h.o] - p))); h.d.xfrc_applied[:] = 0
    return k, n, z, dead, 1, fp, g
if __name__ == "__main__":
    t = time.time(); J = [(k, n, z, dd) for k in "34" for n in OBJ for z in (78., 66., 50.) for dd in (None, 0)]
    with Pool(6) as p: R = p.map(job, J, chunksize=2)
    json.dump(R, open("grasp4.json", "w"))
    for dd in (None, 0):
        for k in "34":
            v = [r for r in R if r[0] == k and r[3] == dd]; print(k, "fingers", "one missing" if dd == 0 else "all", "held", sum(r[4] for r in v), "/", len(v), "pull-out N", round(np.mean([r[5] for r in v]), 1), "lost at 2 N sideways", sum(r[6] > 25 for r in v if r[4]))
    for n in OBJ: print(f"{n:24}", *[f"{k}:{np.mean([r[5] for r in R if r[0]==k and r[1]==n and r[3] is None]):.1f}" for k in "34"])
    print("time", round(time.time() - t))
