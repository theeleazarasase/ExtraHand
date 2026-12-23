"""How much built-in fingertip bend does the linkage finger need?"""
import time
from compare_gait import *; from compare_grasp import OBJ, pull
def g1(a): b, p = a; return b, p, run("L", p, T=8., objz=p["z"], bend=b)
def h1(a):
    b, n, z = a; h = Hand("L", objz=z, tau=.4375, bend=b, **OBJ[n]); s = h.grasp()
    return b, n, z, 0. if s > .03 else pull(h, (0, 0, -1))
if __name__ == "__main__":
    t = time.time(); Bs = (0, 10, 20, 30, 40)
    H = {b: [.12 + .03 * i for i in range(6)] for b in Bs}
    J = [(b, dict(T=T, s=s, hold=a, sw=w, mir=1, z=z)) for b in Bs for T in (.8, 1.4) for s in (.6, .7) for a in H[b] for w in (0., .06) for z in (60., 72.)]
    with Pool(7) as P: R = P.map(g1, J, chunksize=2); Q = P.map(h1, [(b, n, z) for b in Bs for n in OBJ for z in (78., 66., 50.)], chunksize=2)
    for b in Bs:
        r = [x for x in R if x[0] == b and not x[2]["drop"]]; ok = [x for x in r if x[2]["tilt"] < 20]; best = max(ok, key=lambda x: abs(x[2]["rate"]), default=None)
        print("bend", b, "gaits kept", len(r), "steady", len(ok), "of", len([x for x in R if x[0] == b]), "best", best and (best[1], {k: round(float(v), 2) for k, v in best[2].items()}), "| pull-out mean", round(np.mean([q[3] for q in Q if q[0] == b]), 1), "drops", sum(q[3] == 0 for q in Q if q[0] == b), "pinch", round(np.mean([q[3] for q in Q if q[0] == b and q[2] == 78.]), 1))
    print(round(time.time() - t))
