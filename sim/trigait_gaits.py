"""
Scripted-gait screen: can each design rotate the sphere continuously about the palm normal, palm
down, with a hand-written gait (no learning)?  Go / no-go: >= 0.3 rad/s average over 30 s, no drop.

Every gait is a 3-phase cycle (fingers 120° apart in phase). Per finger, phase x in [0, 1):
  stance (x < s):  tendon at Tst (grip); swivel sweeps +A -> -A (turns the object +)
  swing  (x >= s): tendon eases to Tsw (lift or light touch); swivel returns -A -> +A
How each design realises that:
  A6, A9      swivels follow the sweep directly; A9 also position-drives the flexion joints
  A6d         sum of the finger's two tendons = Tst/Tsw, difference = swivel angle via the centring spring
  A4, A2      ring sawtooth (all swivels together); A2 has one spool, so tension stays at Tst
  A3, A1      no swivel: tension cycle only (A1: all fingers together)
  A4c         ring turns steadily (2A per stance); a finger rides it while its tendon is > 0.5
  H3          tendon profile only (trigait.cam_tension): tension above the preload swivels the finger
  C1          one camshaft speed; the lobe shape is trigait.CAM_PROFILE (set from the best H3 gait)
A small grid over period T, amplitude A, swing tension Tsw and stance fraction s is searched per
design; the best non-dropping gait is reported.

  python trigait_gaits.py   -> results_trigait_gaits.json, results_trigait_gaits.md, trigait_gaits.png
"""
import json, itertools, time, numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import trigait
from trigait import SWIVEL_RANGE, K_SW_DIFF, C_DIFF, TAU_MAX, RING_SPEED, CAM_RATE, cam_tension, CONFIGS, kind_of
from trigait_env import TriGaitRotateEnv

SECONDS, GO_RATE = 30.0, 0.3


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
    kind = kind_of(cfg); c = CONFIGS[cfg]
    xs = lambda t: [((t / T) + i / 3) % 1.0 for i in range(3)]
    n2a = lambda v: 2 * np.asarray(v) - 1                # [0,1] command -> action
    def act(t):
        x = xs(t); te = [tension(xi, s, Tst, Tsw) for xi in x]; sw = [sweep(xi, s, A) for xi in x]
        if cfg == "A6": return np.r_[n2a(te), np.array(sw) / SWIVEL_RANGE]
        if cfg == "A9":
            return np.concatenate([[sw[i] / SWIVEL_RANGE, *n2a([0.15 * te[i] / 1.6, 1.3 * te[i] / 1.6])] for i in range(3)])
        if cfg == "A6d":
            out = []
            for i in range(3):
                dlt = sw[i] * K_SW_DIFF / (C_DIFF * TAU_MAX)
                out += [np.clip((te[i] + dlt) / 2, 0, 1), np.clip((te[i] - dlt) / 2, 0, 1)]
            return n2a(out)
        if cfg in ("A4", "A2"):
            ring = sweep((t / T) % 1.0, s, A) / SWIVEL_RANGE
            return np.r_[n2a(te) if cfg == "A4" else n2a([Tst]), ring]
        if cfg == "A3": return n2a(te)
        if cfg == "A1": return n2a([tension((t / T) % 1.0, s, Tst, Tsw)])
        if cfg == "A4c": return np.r_[n2a(te), np.clip(-2 * A / (s * T) / RING_SPEED, -1, 1)]
        if cfg == "H3": return n2a([cam_tension(2 * np.pi * xi, s, p["t0"], 1.0, Tsw) for xi in x])
        if cfg == "C1": return np.array([np.clip((2 * np.pi / T) / CAM_RATE, -1, 1)])
        raise ValueError(cfg)
    return act


def grid(cfg):
    sw = dict(T=[0.6, 0.8, 1.0, 1.5], A=[0.5, 0.65], s=[0.6, 0.67], Tsw=[0.2, 0.35], Tst=[0.8, 1.0])
    if cfg in ("A6", "A9", "A6d", "A4", "A2", "A4c"): g = sw
    elif cfg in ("A3", "A1"): g = dict(T=[0.6, 0.8, 1.0, 1.5], s=[0.6, 0.67], Tsw=[0.0, 0.2, 0.35], Tst=[0.8, 1.0])
    elif cfg == "H3": g = dict(T=[0.6, 0.8, 1.0, 1.5, 3.0], s=[0.6, 0.7], t0=[0.5, 0.6, 0.75], Tsw=[0.2, 0.35, 0.5])
    elif cfg == "C1": g = dict(T=[0.6, 0.8, 1.0, 1.5, 2.0, 3.0])
    keys = list(g); return [dict(zip(keys, v)) for v in itertools.product(*g.values())]


def run(cfg, p, env):
    env.reset(seed=0); act = gait(cfg, env, p); steps = int(SECONDS / env.dt); trace = []
    for k in range(steps):
        _, _, term, _, info = env.step(act(k * env.dt)); trace.append(info["rotation"])
        if term: break
    t = (k + 1) * env.dt
    return dict(params=p, dropped=bool(info["dropped"]), time=t, rotation=float(info["rotation"]),
                rate=float(info["rotation"] / t), peak=float(np.max(np.abs(trace))), trace=trace)


def screen(cfg):
    env = TriGaitRotateEnv(cfg, max_steps=10**6); res = [run(cfg, p, env) for p in grid(cfg)]
    ok = [r for r in res if not r["dropped"]]
    best = max(ok, key=lambda r: r["rate"]) if ok else max(res, key=lambda r: r["time"])
    return best, res


if __name__ == "__main__":
    order = ["A6", "A9", "A6d", "A4c", "A4", "A2", "A3", "A1", "H3", "C1"]
    out, t0 = {}, time.time()
    for cfg in order:
        if cfg == "C1":   # the camshaft lobe is the best H3 tension profile
            h = out["H3"]["best"]["params"]
            trigait.CAM_PROFILE.update(stance=h["s"], t0=h["t0"], tsw=h["Tsw"])
        best, allr = screen(cfg)
        go = bool((not best["dropped"]) and best["rate"] >= GO_RATE)
        out[cfg] = dict(motors=CONFIGS[cfg]["motors"], best=best, go=go, n_gaits=len(allr),
                        n_dropped=sum(r["dropped"] for r in allr))
        print(f"{cfg:4} best {best['rate']:+.3f} rad/s  rot {best['rotation']:+6.2f} rad  peak {best['peak']:.2f}  "
              f"{'DROP at %.1fs' % best['time'] if best['dropped'] else 'no drop'}  "
              f"({out[cfg]['n_dropped']}/{len(allr)} gaits dropped)  -> {'GO' if go else 'no-go'}  {best['params']}")
    print(f"screen took {time.time() - t0:.0f} s")

    L = ["| Design | Motors | Best gait: mean rate (rad/s) | Net rotation in 30 s (rad) | Dropped? | Gaits that dropped | **Go (≥ 0.3 rad/s, 30 s, no drop)** | Best gait parameters |",
         "|---|---|---|---|---|---|---|---|"]
    for cfg, r in out.items():
        b = r["best"]; pp = ", ".join(f"{k}={v}" for k, v in b["params"].items())
        L.append(f"| {cfg} | {r['motors']} | {b['rate']:+.3f} | {b['rotation']:+.2f} | "
                 f"{'at %.1f s' % b['time'] if b['dropped'] else 'no'} | {r['n_dropped']}/{r['n_gaits']} | **{'GO' if r['go'] else 'no-go'}** | {pp} |")
    open("results_trigait_gaits.md", "w").write("\n".join(L) + "\n")
    json.dump({k: dict(v, best={kk: vv for kk, vv in v["best"].items() if kk != "trace"}) for k, v in out.items()},
              open("results_trigait_gaits.json", "w"), indent=1)

    fig, ax = plt.subplots(figsize=(9, 5), dpi=110)
    for cfg, r in out.items():
        tr = r["best"]["trace"]; ax.plot(np.arange(1, len(tr) + 1) * 0.05, tr, lw=2 if r["go"] else 1.2,
                                         ls="-" if r["go"] else "--", label=f"{cfg} ({r['motors']} motor{'s' * (r['motors'] > 1)})")
    ax.axhline(0, color="k", lw=0.6); ax.plot([0, SECONDS], [0, GO_RATE * SECONDS], color="grey", lw=0.8, ls=":", label="go threshold 0.3 rad/s")
    ax.set_xlabel("time (s)"); ax.set_ylabel("object rotation about palm normal (rad)")
    ax.set_title("Scripted-gait screen, palm-down 54 mm sphere (best gait per design)")
    ax.legend(fontsize=8, ncol=2); plt.tight_layout(); plt.savefig("trigait_gaits.png"); print("wrote trigait_gaits.png")
