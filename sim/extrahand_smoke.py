"""
CPU smoke test of the palm-down rotation env for A6 and A3.

1. gymnasium's env checker
2. three fixed policies, 3 episodes x 200 steps (10 s) each:
     hold     keep the grasp command (expect ~0 reward, no drop)
     random   uniform random actions (expect drops -> negative return)
     stroke   hold the tendons, sweep every available swivel servo together +-20° at 0.5 Hz
              (A6: bounded back-and-forth object rotation, |ω| > 0 ; A3: nothing to sweep)
3. a short PPO run (stable-baselines3, 4 envs, 20k steps) to show the env trains end to end

  python extrahand_smoke.py [steps]   -> results_extrahand_smoke.json
"""
import sys, time, json, numpy as np
from gymnasium.utils.env_checker import check_env
from extrahand_env import ExtraHandRotateEnv

PPO_STEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 20_000


def policy(name, env, rng):
    nf = env.nflex
    def act(t):
        if name == "hold": return env.a_grasp
        if name == "random": return rng.uniform(-1, 1, env.nu).astype(np.float32)
        a = env.a_grasp.copy(); a[nf:] = 0.5 * np.sin(2 * np.pi * 0.5 * t * env.dt); return a
    return act


def rollout(cfg, name, eps=3, steps=200):
    env = ExtraHandRotateEnv(cfg, max_steps=steps); rng = np.random.default_rng(0); out = []
    t0 = time.time(); n = 0
    for ep in range(eps):
        env.reset(seed=ep); act = policy(name, env, rng); R = 0.0; absw = []
        for t in range(steps):
            _, r, term, trunc, info = env.step(act(t)); R += r; n += 1; absw.append(abs(info["omega"]))
            if term or trunc: break
        out.append(dict(ret=R, steps=t + 1, dropped=info["dropped"], net_rotation=info["rotation"],
                        mean_abs_omega=float(np.mean(absw))))
    sps = n / (time.time() - t0)
    s = dict(mean_return=float(np.mean([o["ret"] for o in out])), drop_rate=float(np.mean([o["dropped"] for o in out])),
             mean_abs_omega=float(np.mean([o["mean_abs_omega"] for o in out])),
             mean_net_rotation=float(np.mean([o["net_rotation"] for o in out])),
             mean_steps=float(np.mean([o["steps"] for o in out])), env_steps_per_s=sps, episodes=out)
    print(f"  {cfg} {name:6}  return {s['mean_return']:7.2f}  drop {s['drop_rate']:.2f}  steps {s['mean_steps']:5.0f}  "
          f"|ω| {s['mean_abs_omega']:.3f} rad/s  net rot {s['mean_net_rotation']:+.3f} rad  ({sps:.0f} env steps/s)")
    return s


def ppo(cfg):
    from stable_baselines3 import PPO
    from stable_baselines3.common.env_util import make_vec_env
    venv = make_vec_env(lambda: ExtraHandRotateEnv(cfg, max_steps=200), n_envs=4, seed=0)
    model = PPO("MlpPolicy", venv, n_steps=512, batch_size=256, n_epochs=5, learning_rate=3e-4,
                gamma=0.99, verbose=0, seed=0, device="cpu")
    t0 = time.time(); model.learn(PPO_STEPS); dt = time.time() - t0
    rets = [e["r"] for e in model.ep_info_buffer]; lens = [e["l"] for e in model.ep_info_buffer]
    s = dict(timesteps=PPO_STEPS, wall_s=dt, steps_per_s=PPO_STEPS / dt,
             recent_mean_return=float(np.mean(rets)) if rets else None,
             recent_mean_len=float(np.mean(lens)) if lens else None, n_recent_episodes=len(rets))
    print(f"  {cfg} PPO {PPO_STEPS} steps in {dt:.0f} s ({s['steps_per_s']:.0f}/s): "
          f"recent episodes return {s['recent_mean_return']}, length {s['recent_mean_len']}")
    return s


if __name__ == "__main__":
    res = {}
    for cfg in ("A6", "A3"):
        print(f"[{cfg}] check_env"); check_env(ExtraHandRotateEnv(cfg), skip_render_check=True)
        res[cfg] = {p: rollout(cfg, p) for p in ("hold", "random", "stroke")}
        res[cfg]["ppo"] = ppo(cfg)
    json.dump(res, open("results_extrahand_smoke.json", "w"), indent=1)
