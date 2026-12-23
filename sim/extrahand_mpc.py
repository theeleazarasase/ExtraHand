"""
Sampling-based MPC (predictive sampling, as in MuJoCo MPC) for palm-down rotation, scored by twist and tilt.
Sampling MPC for the extraHand env, with the settings of the earlier Model O study: same horizon, samples,
noise, replanning, drift and drop terms. Two objectives:

  --cost omega   the original: progress = integral of omega . n_palm (also counts tumbling)
  --cost twist   progress = twist about the palm normal; a rollout whose tilt passes MAX_TILT counts as a near-drop

The controller sees the true simulator state (privileged): an upper bound on what a design can do with smart
control, not a deployable controller. Every run is reported by twist and tilt, whatever the objective.

  python extrahand_mpc.py [--designs A3,L3S] [--cost twist] [--seconds 30]  -> results_extrahand_mpc_<cost>.json / .md
"""
import json, sys, copy, time, numpy as np, mujoco
from multiprocessing import Pool
from extrahand_env import ExtraHandRotateEnv
from extrahand import CONFIGS

H, KNOTS, N_SAMPLES, SIGMA, REPLAN = 0.6, 4, 16, 0.3, 2      # as in the Model O study
W_DRIFT, W_DROP, W_CAP, DROP_PLAN = 2000.0, 100.0, 0.8, 0.02
SEEDS, GO_RATE, MAX_TILT = (0, 1, 2), 0.3, 20.0


class Sim:
    """Save/restore everything a rollout changes, including the env's twist bookkeeping."""

    def __init__(self, env):
        self.env = env; self.spec = mujoco.mjtState.mjSTATE_INTEGRATION

    def save(self):
        e = self.env; s = np.zeros(mujoco.mj_stateSize(e.m, self.spec)); mujoco.mj_getState(e.m, e.d, s, self.spec)
        return s, e.m.eq_data.copy(), copy.copy(e.drive.__dict__), e.rot, e.t, e.twist, e._tw_prev

    def load(self, st):
        e = self.env; s, eq, drv, rot, t, tw, twp = st
        mujoco.mj_setState(e.m, e.d, s, self.spec); e.m.eq_data[:] = eq
        for k, v in drv.items():
            e.drive.__dict__[k] = copy.copy(v) if isinstance(v, list) else v
        e.rot, e.t, e.twist, e._tw_prev = rot, t, tw, twp; mujoco.mj_forward(e.m, e.d)


def spline(knots, n_steps):
    x = np.linspace(0, KNOTS - 1, n_steps)
    i = np.minimum(x.astype(int), KNOTS - 2); f = (x - i)[:, None]
    return (1 - f) * knots[i] + f * knots[i + 1]


def rollout(env, sim, st, knots, n_steps, cost):
    sim.load(st); p0 = env.p0
    prog = (lambda: env.rot) if cost == "omega" else (lambda: env.twist)
    r0 = prog(); sgn = np.sign(r0) if abs(r0) > 0.2 else 0.0          # once it has started turning, keep that direction
    gain = lambda: min(sgn * (prog() - r0) if sgn else abs(prog() - r0), W_CAP * H)
    for a in spline(knots, n_steps):
        _, _, term, _, info = env.step(np.clip(a, -1, 1))
        drift = np.linalg.norm(env.d.xpos[env.obj] - p0)
        if term or drift > DROP_PLAN or (cost == "twist" and info["tilt"] > MAX_TILT): return -gain() + W_DROP
    return -gain() + W_DRIFT * drift ** 2


def control(job):
    design, seed, seconds, cost = job
    env = ExtraHandRotateEnv(design, max_steps=10**6); env.reset(seed=seed); sim = Sim(env)
    rng = np.random.default_rng(seed); n_h = int(round(H / env.dt))
    plan = np.tile(env.a_grasp, (KNOTS, 1)).astype(float)
    steps = int(seconds / env.dt); k = 0; t0 = time.time(); dropped = False; tilts, actions = [], []
    while k < steps:
        st = sim.save()
        cands = [plan] + [np.clip(plan + SIGMA * rng.standard_normal(plan.shape), -1, 1) for _ in range(N_SAMPLES)]
        costs = [rollout(env, sim, st, c, n_h, cost) for c in cands]
        plan = cands[int(np.argmin(costs))]
        sim.load(st)
        for a in spline(plan, n_h)[:REPLAN]:
            a = np.clip(a, -1, 1); _, _, term, _, info = env.step(a); k += 1
            tilts.append(info["tilt"]); actions.append(a.tolist())
            if info["dropped"]: dropped = True
            if term: break
        if dropped: break
        shift = REPLAN / n_h * (KNOTS - 1)
        x = np.clip(np.arange(KNOTS) + shift, 0, KNOTS - 1); i = np.minimum(x.astype(int), KNOTS - 2); f = (x - i)[:, None]
        plan = (1 - f) * plan[i] + f * plan[i + 1]
    t = max(k * env.dt, 1e-9)
    r = dict(design=design, seed=seed, cost=cost, time=float(t), dropped=dropped, wall_s=time.time() - t0,
             omega_rate=abs(env.rot) / t, twist=float(env.twist), twist_rate=abs(env.twist) / t,
             tilt_med=float(np.median(tilts)), tilt95=float(np.percentile(tilts, 95)), tilt_max=float(np.max(tilts)),
             actions=actions)
    r["go"] = bool(not dropped and r["twist_rate"] >= GO_RATE and r["tilt95"] <= MAX_TILT and t >= seconds - 1e-6)
    return r


if __name__ == "__main__":
    arg = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
    designs, cost, seconds = arg("--designs", "A3,L3S").split(","), arg("--cost", "twist"), float(arg("--seconds", 30))
    jobs = [(d, s, seconds, cost) for d in designs for s in SEEDS]
    with Pool(min(8, len(jobs))) as pool: res = pool.map(control, jobs, chunksize=1)
    out = {}
    L = [f"## Sampling MPC, cost = {cost}", "",
         f"{N_SAMPLES} plans per step, {H} s horizon, replanned every 0.1 s, {seconds:.0f} s per run, seeds {SEEDS}. "
         f"A dropped run counts as 0 rad/s. Go: twist rate ≥ {GO_RATE} rad/s, no drop, 95th-percentile tilt ≤ {MAX_TILT:.0f}°.", "",
         "| Design | Motors | Seed | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th / max (deg) | Dropped | Go |",
         "|---|---|---|---|---|---|---|---|"]
    for d in designs:
        rr = [r for r in res if r["design"] == d]
        tw = np.array([0.0 if r["dropped"] else r["twist_rate"] for r in rr])
        om = np.array([0.0 if r["dropped"] else r["omega_rate"] for r in rr])
        out[d] = dict(motors=CONFIGS[d]["motors"], twist_rate_mean=float(tw.mean()), twist_rate_sd=float(tw.std()),
                      omega_rate_mean=float(om.mean()), omega_rate_sd=float(om.std()), drops=sum(r["dropped"] for r in rr),
                      go=sum(r["go"] for r in rr), runs=[{k: v for k, v in r.items() if k != "actions"} for r in rr])
        for r in rr:
            L.append(f"| {d} | {CONFIGS[d]['motors']} | {r['seed']} | {r['twist_rate']:.3f} | {r['omega_rate']:.3f} | "
                     f"{r['tilt_med']:.0f} / {r['tilt95']:.0f} / {r['tilt_max']:.0f} | {'yes at %.1f s' % r['time'] if r['dropped'] else 'no'} | "
                     f"{'GO' if r['go'] else 'no-go'} |")
        L.append(f"| **{d}** | | **mean ± sd** | **{tw.mean():.3f} ± {tw.std():.3f}** | **{om.mean():.3f} ± {om.std():.3f}** | | "
                 f"{out[d]['drops']}/{len(rr)} | {out[d]['go']}/{len(rr)} |")
        print(f"{d}: twist {tw.mean():.3f} ± {tw.std():.3f}, ω·n {om.mean():.3f} ± {om.std():.3f} rad/s, drops {out[d]['drops']}/{len(rr)}, "
              f"tilt95 {[round(r['tilt95']) for r in rr]}, go {out[d]['go']}/{len(rr)}, wall {np.mean([r['wall_s'] for r in rr]):.0f} s/run")
    json.dump(out, open(f"results_extrahand_mpc_{cost}.json", "w"), indent=1)
    json.dump({f"{r['design']}_{r['seed']}": r["actions"] for r in res}, open(f"mpc_actions_{cost}.json", "w"))
    open(f"results_extrahand_mpc_{cost}.md", "w").write("\n".join(L) + "\n"); print("\n".join(L))
