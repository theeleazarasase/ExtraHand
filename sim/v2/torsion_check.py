"""Why the first L3S study said GO: the same linkage gaits with the old 20 mm spin-friction radius and with realistic values."""
from compare_gait import *
def g(a): tr, mu, p = a; return tr, mu, run("L", p, T=8., objz=p["z"], tors=tr, mu=mu)
if __name__ == "__main__":
    J = [(tr, mu, p) for tr, mu in ((.02, 1.2), (.02, .9), (.005, .9), (.003, .9)) for p in [dict(T=T, s=s, hold=a, sw=b, mir=1, z=z) for T in (.6, 1.) for s in (.6, .7) for a in (.24, .28, .35, .6) for b in (0., .1) for z in (66., 78.)]]
    with Pool(7) as P: R = P.map(g, J, chunksize=2)
    for k in dict.fromkeys((r[0], r[1]) for r in R):
        v = [r[2] for r in R if (r[0], r[1]) == k]; ok = [x for x in v if not x["drop"] and x["tilt"] < 20]; print("spin radius mm", k[0] * 1000, "mu", k[1], "kept", sum(not x["drop"] for x in v), "steady", len(ok), "of", len(v), "best steady rate", round(max([abs(x["rate"]) for x in ok], default=0), 2))
