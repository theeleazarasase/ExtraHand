"""
Sensitivity of the scripted-gait results to modelling choices the original screen fixed.

Re-runs each design's best steady gait (results_extrahand_gaits.json) under one change at a time:
  torsion   fingertip torsional friction (MuJoCo length, m). The model uses 0.02 m, i.e. a 20 mm
            spin-friction radius on a 7.5 mm fingertip; a silicone pad patch is a few mm.
  mu        sliding friction of pads and object (MuJoCo uses the larger of the two geoms; the model
            has pads 1.2, object 1.0, so 1.2 everywhere).
  mass      object mass (model 75 g; tangerines run about 60-120 g).
  latency   control delay of one step (50 ms); the model applies each action at once.
Scores use the same Go rule as extrahand_gaits.py (|twist| >= 0.3 rad/s, no drop, tilt95 <= 20°),
over 3 starting offsets.

  python extrahand_sensitivity.py   -> results_extrahand_sensitivity.md, results_extrahand_sensitivity.json
"""
import json, numpy as np
import extrahand_gaits as G
from extrahand_env import ExtraHandRotateEnv

SEEDS = (0, 1, 2)
VARIANTS = [("baseline", {}),
            ("torsion 5 mm", dict(torsion=0.005)), ("torsion 2 mm", dict(torsion=0.002)),
            ("mu 0.8", dict(mu=0.8)), ("mu 0.6", dict(mu=0.6)),
            ("mass 110 g", dict(obj_m=0.110)),
            ("latency 50 ms", dict(latency=1))]


class Delayed:
    """Wraps a gait so the env receives each action `n` control steps late."""
    def __init__(self, act, n): self.act, self.n, self.buf = act, n, []
    def __call__(self, t):
        self.buf.append(self.act(t))
        return self.buf[-1 - self.n] if len(self.buf) > self.n else self.buf[0]


def make_env(cfg, v):
    env = ExtraHandRotateEnv(cfg, max_steps=10**6, obj_m=v.get("obj_m", 0.075))
    m = env.m
    if "torsion" in v:
        m.geom_friction[:, 1] = v["torsion"]   # a contact takes the larger of its two geoms' values
    if "mu" in v:
        m.geom_friction[:, 0] = v["mu"]
    if "torsion" in v or "mu" in v:
        env._settle()               # re-grasp with the changed contact model
    return env


def score(cfg, p, v):
    env = make_env(cfg, v); runs = []
    for seed in SEEDS:
        if v.get("latency"):
            orig = G.gait
            G.gait = lambda c, e, q, _o=orig: Delayed(_o(c, e, q), v["latency"])
            try: r = G.run(cfg, p, env, seed)
            finally: G.gait = orig
        else:
            r = G.run(cfg, p, env, seed)
        runs.append(r)
    return dict(rate=float(np.mean([r["rate"] for r in runs])), tilt95=float(np.mean([r["tilt95"] for r in runs])),
                drops=sum(r["dropped"] for r in runs), go=sum(r["go"] for r in runs), n=len(runs))


if __name__ == "__main__":
    res = json.load(open("results_extrahand_gaits.json"))
    cfgs = [c for c in ("A6", "A6d", "A9", "A4c", "A3", "A4") if c in res]
    out = {}
    for cfg in cfgs:
        p = res[cfg]["best"]["params"]; out[cfg] = {}
        for name, v in VARIANTS:
            s = out[cfg][name] = score(cfg, p, v)
            print(f"{cfg:4} {name:14} rate {s['rate']:+.3f}  tilt95 {s['tilt95']:5.1f}  drops {s['drops']}/{s['n']}  go {s['go']}/{s['n']}", flush=True)
    names = [n for n, _ in VARIANTS]
    L = ["| Design | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for cfg in cfgs:
        L.append(f"| {cfg} | " + " | ".join(f"{out[cfg][n]['rate']:+.2f} ({out[cfg][n]['go']}/{out[cfg][n]['n']} go)" for n in names) + " |")
    L += ["", "Each cell: mean twist rate in rad/s of the design's best steady gait, and how many of 3 starts meet Go "
          "(|twist| ≥ 0.3 rad/s, no drop, tilt95 ≤ 20°). One change per column."]
    open("results_extrahand_sensitivity.md", "w").write("\n".join(L) + "\n")
    json.dump(out, open("results_extrahand_sensitivity.json", "w"), indent=1)
    print("\n".join(L))
