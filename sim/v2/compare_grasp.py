"""Tendon vs linkage on the same hand: does it hold, how hard must you pull to take the object out, how far does it give sideways."""
import json, time, numpy as np, mujoco
from multiprocessing import Pool
from hand import *
OBJ = {"ball 30 mm": dict(obj=("sphere", .015)), "ball 40 mm": dict(obj=("sphere", .020)), "ball 54 mm": dict(obj=("sphere", .027)), "ball 66 mm": dict(obj=("sphere", .033)), "can 50 x 80 mm": dict(obj=("cyl", .025, .040)),
       "rod 25 mm, across": dict(obj=("cyl", .0125, .045), lying=True), "cube 40 mm": dict(obj=("box", .020, .020, .020)), "flat box 60 x 40 x 20": dict(obj=("box", .030, .020, .010))}
# Equal servo torque, 0.44 N m. Linkage: servo turns 1:1 with the finger. Tendon: 5 mm spool, 4.0 / 2.6 mm joint arms -> 0.35 N m at the first joint,
# less capstan friction at 15 degrees of curl per joint plus 20 degrees of routing (mu 0.10 and 0.20 for braided PE on PETG).
CASE = {"L": ("L", .4375), "T ideal": ("T", .35), "T mu0.1": ("T", .35 * .916), "T mu0.2": ("T", .35 * .84)}
def pull(h, ax, rate=8.0, top=40.0):
    d, m = h.d, h.m; p = d.xpos[h.o].copy(); f = 0.
    while f < top:
        f += rate * .002; d.xfrc_applied[h.o, :3] = np.array(ax) * f; mujoco.mj_step(m, d)
        if np.linalg.norm(d.xpos[h.o] - p) > .025: break
    d.xfrc_applied[:] = 0; return f
def job(a):
    drive, n, z, mu = a; dr, tau = CASE[drive]; h = Hand(dr, objz=z, mu=mu, mass=.075, tau=tau, **OBJ[n]); s = h.grasp()
    if s > .03: return drive, n, z, mu, dict(hold=False, pull=0., give=None)
    st = h.d.qpos.copy(), h.d.qvel.copy(), h.d.act.copy(); fp = pull(h, (0, 0, -1))
    h.grasp(); p = h.d.xpos[h.o].copy(); h.d.xfrc_applied[h.o, 0] = 2.
    for _ in range(500): mujoco.mj_step(h.m, h.d)
    g = 1000 * float(np.linalg.norm(h.d.xpos[h.o] - p)); h.d.xfrc_applied[:] = 0
    return drive, n, z, mu, dict(hold=True, pull=fp, give=g)
if __name__ == "__main__":
    t = time.time(); J = [(d, n, z, mu) for d in CASE for n in OBJ for z in (78., 66., 50.) for mu in (.6, .9)]
    with Pool(7) as p: R = p.map(job, J, chunksize=2)
    json.dump([list(r[:4]) + [r[4]] for r in R], open("compare_grasp.json", "w"), indent=0)
    print("time", round(time.time() - t)); X = {tuple(r[:4]): r[4] for r in R}
    for n in OBJ: print(f"{n:24}" + "".join((f"{np.mean([X[d, n, z, .9]['pull'] for z in (78., 66., 50.)]):.1f}").rjust(10) for d in CASE))
    for mu in (.6, .9):
        for d in CASE:
            v = [r[4] for r in R if r[0] == d and r[3] == mu]; tip = [r[4] for r in R if r[0] == d and r[3] == mu and r[2] == 78.]; print("mu", mu, f"{d:8}", "held", sum(x["hold"] for x in v), "/", len(v), " mean pull-out", round(np.mean([x["pull"] for x in v]), 1), " fingertip pinch only", round(np.mean([x["pull"] for x in tip]), 1), " median give", round(np.median([x["give"] for x in v if x["hold"]]), 2), " lost at 2 N sideways", sum(x["give"] > 25 for x in v if x["hold"]))
