"""
Scripted-gait screen: can each design rotate the sphere continuously about the palm normal, palm
down, with a hand-written gait (no learning)?  Go / no-go: |twist| >= 0.3 rad/s average over 30 s about
the palm normal, no drop, and the object's axis kept within 20° of the palm normal (95th percentile).

Every gait is a 3-phase cycle (fingers 120° apart in phase). Per finger, phase x in [0, 1):
  stance (x < s):  tendon at Tst (grip); swivel sweeps +A -> -A (turns the object +)
  swing  (x >= s): tendon eases to Tsw (lift or light touch); swivel returns -A -> +A
How each design realises that:
  A6, A9      swivels follow the sweep directly; A9 also position-drives the flexion joints
  A6d         sum of the finger's two tendons = Tst/Tsw, difference = swivel angle via the centring spring
  A4, A2      ring sawtooth (all swivels together); A2 has one spool, so tension stays at Tst
  A3, A1      no swivel: tension cycle only (A1: all fingers together)
  L3S         no swivel: the same cycle as A3, as proximal angle targets for the linkage fingers
  A4c         ring turns steadily (2A per stance); a finger rides it while its tendon is > 0.5
  H3          tendon profile only (extrahand.cam_tension): tension above the preload swivels the finger
  C1          one camshaft speed; the lobe shape is extrahand.CAM_PROFILE (set from the best H3 gait)
A small grid over period T, amplitude A, swing tension Tsw and stance fraction s is searched per
design, plus the mirror-image gait (swivel sweep and wave order both flipped) where the mechanism
allows it. The hand is mirror-symmetric, so the direction of rotation is a free choice: the fastest
gait by |twist rate| among those that keep the axis steady is reported, then re-run from 4 more
starting offsets. "Swing contact" is the share of swing time a finger still
presses on the object (> 0.05 N): near 100% means the gait slides the swing finger back instead of
lifting it.

  python extrahand_gaits.py   -> results_extrahand_gaits.json, results_extrahand_gaits.md, extrahand_gaits.png
"""
import json, itertools, time, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import mujoco
import extrahand
from extrahand import (SWIVEL_RANGE, K_SW_DIFF, C_DIFF, TAU_MAX, RING_SPEED, CAM_RATE, cam_tension, CONFIGS, kind_of,
                      direct_targets, direct_action)
from extrahand_env import ExtraHandRotateEnv

SECONDS, GO_RATE = 30.0, 0.3
MAX_TILT = 20.0          # deg, 95th-percentile tilt of the object axis allowed for Go
ROBUST_SEEDS = (1, 2, 3, 4)


def tension(x, s, Tst, Tsw):
    if x < s: return Tst
    y = (x - s) / (1 - s); r = 0.2                     # ease down / back up over 20% of the swing
    if y < r: return Tst + (Tsw - Tst) * y / r
    if y > 1 - r: return Tsw + (Tst - Tsw) * (y - (1 - r)) / r
    return Tsw


def sweep(x, s, A):
    return A - 2 * A * x / s if x < s else -A + 2 * A * (x - s) / (1 - s)


def gait(cfg, env, p):
    """Returns action(t) for design cfg and gait parameters p."""
    T, A, s, Tst, Tsw = p["T"], p.get("A", 0), p.get("s", 0.67), p.get("Tst", 0.8), p.get("Tsw", 0.3)
    mir = p.get("mirror", 1)                             # -1: mirror image (sweep sign and wave order flipped)
    A *= mir
    kind = kind_of(cfg); c = CONFIGS[cfg]
    xs = lambda t: [((t / T) + mir * i / 3) % 1.0 for i in range(3)]
    n2a = lambda v: 2 * np.asarray(v) - 1                # [0,1] command -> action
    def act(t):
        x = xs(t); te = [tension(xi, s, Tst, Tsw) for xi in x]; sw = [sweep(xi, s, A) for xi in x]
        if cfg == "A6": return np.r_[n2a(te), np.array(sw) / SWIVEL_RANGE]
        if cfg == "A9":
            return np.concatenate([[sw[i] / SWIVEL_RANGE, *direct_action(*direct_targets(te[i]))] for i in range(3)])
        if cfg == "A6d":
            out = []
            for i in range(3):
                dlt = sw[i] * K_SW_DIFF / (C_DIFF * TAU_MAX)
                out += [np.clip((te[i] + dlt) / 2, 0, 1), np.clip((te[i] - dlt) / 2, 0, 1)]
            return n2a(out)
        if cfg in ("A4", "A2"):
            ring = sweep((t / T) % 1.0, s, A) / SWIVEL_RANGE
            return np.r_[n2a(te) if cfg == "A4" else n2a([Tst]), ring]
        if cfg in ("A3", "L3S"): return n2a(te)     # L3S: command -> proximal angle target (linkage)
        if cfg == "A1": return n2a([tension((t / T) % 1.0, s, Tst, Tsw)])
        if cfg == "A4c": return np.r_[n2a(te), np.clip(-2 * A / (s * T) / RING_SPEED, -1, 1)]
        if cfg == "H3": return n2a([cam_tension(2 * np.pi * xi, s, p["t0"], 1.0, Tsw) for xi in x])
        if cfg == "C1": return np.array([np.clip((2 * np.pi / T) / CAM_RATE, -1, 1)])
        raise ValueError(cfg)
    return act


def grid(cfg):
    sw = dict(T=[0.6, 0.8, 1.0, 1.5], A=[0.5, 0.65], s=[0.6, 0.67], Tsw=[0.2, 0.35], Tst=[0.8, 1.0])
    if cfg in ("A6", "A9", "A6d", "A4", "A2", "A4c"): g = sw
    elif cfg in ("A3", "A1", "L3S"): g = dict(T=[0.6, 0.8, 1.0, 1.5], s=[0.6, 0.67], Tsw=[0.0, 0.2, 0.35], Tst=[0.8, 1.0])
    elif cfg == "H3": g = dict(T=[0.6, 0.8, 1.0, 1.5, 3.0], s=[0.6, 0.7], t0=[0.5, 0.6, 0.75], Tsw=[0.2, 0.35, 0.5])
    elif cfg == "C1": g = dict(T=[0.6, 0.8, 1.0, 1.5, 2.0, 3.0])
    if cfg not in ("H3", "C1", "A4c"): g["mirror"] = [1, -1]   # H3/C1/A4c swivel only one way (spring, ratchet)
    keys = list(g); return [dict(zip(keys, v)) for v in itertools.product(*g.values())]


def finger_forces(env):
    """Normal force (N) each finger, any link, applies to the object."""
    m, d, F, w = env.m, env.d, np.zeros(3), np.zeros(6)
    for i in range(d.ncon):
        b1, b2 = m.geom_bodyid[d.contact[i].geom1], m.geom_bodyid[d.contact[i].geom2]
        if env.obj not in (b1, b2): continue
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b2 if b1 == env.obj else b1) or ""
        if name[:2] in extrahand.FINGERS:
            mujoco.mj_contactForce(m, d, i, w); F[int(name[1])] += w[0]
    return F


def run(cfg, p, env, seed=0):
    env.reset(seed=seed); act = gait(cfg, env, p); steps = int(SECONDS / env.dt); trace, tilt, drift = [], [], []
    s, T, mir, swing = p.get("s", 0.67), p["T"], p.get("mirror", 1), []
    for k in range(steps):
        t = k * env.dt
        _, _, term, _, info = env.step(act(t))
        trace.append(info["twist"]); tilt.append(info["tilt"]); drift.append(info["drift"])
        F = finger_forces(env)
        swing += [F[i] > 0.05 for i in range(3) if ((t / T) + mir * i / 3) % 1.0 >= s]
        if term: break
    t = (k + 1) * env.dt
    r = dict(params=p, seed=seed, dropped=bool(info["dropped"]), time=t, twist=float(info["twist"]),
             rate=float(info["twist"] / t), omega_rate=float(info["rotation"] / t), peak=float(np.max(np.abs(trace))),
             tilt_med=float(np.median(tilt)), tilt95=float(np.percentile(tilt, 95)),
             drift_mean=float(np.mean(drift)), swing_contact=float(np.mean(swing)) if swing else float("nan"), trace=trace)
    r["go"] = bool(not r["dropped"] and abs(r["rate"]) >= GO_RATE and r["tilt95"] <= MAX_TILT)
    return r


def screen(cfg):
    """Best gait: fastest |twist rate| among gaits that keep the axis (tilt95 <= MAX_TILT) without a
    drop; if none does, the fastest non-dropping gait (reported as no-go). The best gait is then
    re-run from ROBUST_SEEDS more starting offsets."""
    env = ExtraHandRotateEnv(cfg, max_steps=10**6); res = [run(cfg, p, env) for p in grid(cfg)]
    ok = [r for r in res if not r["dropped"]]
    steady = [r for r in ok if r["tilt95"] <= MAX_TILT]
    pool = steady or ok
    best = max(pool, key=lambda r: abs(r["rate"])) if pool else max(res, key=lambda r: r["time"])
    rerun = [run(cfg, best["params"], env, seed) for seed in ROBUST_SEEDS]
    return best, res, rerun


if __name__ == "__main__":
    order = ["A6", "A9", "A6d", "A4c", "A4", "A2", "A3", "A1", "H3", "C1"]
    out, t0 = {}, time.time()
    for cfg in order:
        if cfg == "C1":   # the camshaft lobe is the best H3 tension profile
            h = out["H3"]["best"]["params"]
            extrahand.CAM_PROFILE.update(stance=h["s"], t0=h["t0"], tsw=h["Tsw"])
        best, allr, rerun = screen(cfg)
        fast = max([r for r in allr if not r["dropped"]] or allr, key=lambda r: abs(r["rate"]))
        out[cfg] = dict(motors=CONFIGS[cfg]["motors"], best=best, go=best["go"], n_gaits=len(allr),
                        n_dropped=sum(r["dropped"] for r in allr), n_steady=sum(r["tilt95"] <= MAX_TILT and not r["dropped"] for r in allr),
                        robust=sum(r["go"] for r in [best] + rerun), n_robust=1 + len(ROBUST_SEEDS),
                        robust_rates=[r["rate"] for r in rerun],
                        fastest_any_tilt=dict(rate=fast["rate"], tilt95=fast["tilt95"], params=fast["params"]))
        print(f"{cfg:4} best {best['rate']:+.3f} rad/s (omega {best['omega_rate']:+.3f})  tilt med/95 {best['tilt_med']:.0f}/{best['tilt95']:.0f} deg  "
              f"drift {1000*best['drift_mean']:.0f} mm  {'DROP at %.1fs' % best['time'] if best['dropped'] else 'no drop'}  "
              f"swing contact {best['swing_contact']:.0%}  steady {out[cfg]['n_steady']}/{len(allr)}  robust {out[cfg]['robust']}/{out[cfg]['n_robust']}  "
              f"-> {'GO' if best['go'] else 'no-go'}  {best['params']}  | fastest any tilt {fast['rate']:+.3f} @ tilt95 {fast['tilt95']:.0f}")
    print(f"screen took {time.time() - t0:.0f} s")

    L = ["| Design | Motors | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th (deg) | Centre drift (mm) | Swing contact | Steady gaits | Holds on 5 starts | **Go** | Fastest gait at any tilt | Best gait parameters |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for cfg, r in out.items():
        b, f = r["best"], r["fastest_any_tilt"]; pp = ", ".join(f"{k}={v}" for k, v in b["params"].items())
        L.append(f"| {cfg} | {r['motors']} | {b['rate']:+.3f} | {b['omega_rate']:+.3f} | {b['tilt_med']:.0f} / {b['tilt95']:.0f} | "
                 f"{1000*b['drift_mean']:.0f} | {b['swing_contact']:.0%} | {r['n_steady']}/{r['n_gaits']} | {r['robust']}/{r['n_robust']} | "
                 f"**{'GO' if r['go'] else 'no-go'}**{' (drop at %.1f s)' % b['time'] if b['dropped'] else ''} | {f['rate']:+.3f} @ {f['tilt95']:.0f}° | {pp} |")
    L += ["", f"Go: |twist rate| ≥ {GO_RATE} rad/s over {SECONDS:.0f} s, no drop, 95th-percentile tilt ≤ {MAX_TILT:.0f}°. "
          "Twist is the rotation about the palm normal from the swing-twist split of the orientation change; "
          "ω·n is the old metric (integral of ω·n_palm), which also counts tumbling. Steady gaits: gaits in the grid "
          f"with no drop and tilt95 ≤ {MAX_TILT:.0f}°. Holds on 5 starts: the best gait re-run from {len(ROBUST_SEEDS)} more "
          "random start offsets, counting runs that still meet Go."]
    open("results_extrahand_gaits.md", "w").write("\n".join(L) + "\n")
    json.dump({k: dict(v, best={kk: vv for kk, vv in v["best"].items() if kk != "trace"}) for k, v in out.items()},
              open("results_extrahand_gaits.json", "w"), indent=1)

    fig, ax = plt.subplots(figsize=(9, 5), dpi=110)
    for cfg, r in out.items():
        tr = np.array(r["best"]["trace"]); sg = np.sign(r["best"]["rate"]) or 1
        ax.plot(np.arange(1, len(tr) + 1) * 0.05, sg * tr, lw=2 if r["go"] else 1.2,
                ls="-" if r["go"] else "--", label=f"{cfg} ({r['motors']} motor{'s' * (r['motors'] > 1)})")
    ax.axhline(0, color="k", lw=0.6); ax.plot([0, SECONDS], [0, GO_RATE * SECONDS], color="grey", lw=0.8, ls=":", label="go threshold 0.3 rad/s")
    ax.set_xlabel("time (s)"); ax.set_ylabel("twist about palm normal, in the gait's direction (rad)")
    ax.set_title(f"Scripted-gait screen, palm-down 54 mm sphere (best steady gait per design, tilt95 ≤ {MAX_TILT:.0f}°)")
    ax.legend(fontsize=8, ncol=2); plt.tight_layout(); plt.savefig("extrahand_gaits.png"); print("wrote extrahand_gaits.png")
