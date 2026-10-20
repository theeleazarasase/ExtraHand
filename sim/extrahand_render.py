"""Render the extraHand hand in each actuation configuration: palm-down grasp of the 54 mm sphere,
then the command "swivel finger 0 by +30°" so the coupling is visible (A6 moves one finger,
A4/A2 move all three through the ring gear, A3/A1 cannot swivel).  -> extrahand.png
The extended candidates (A9, A6d, A4c, H3, C1) are shown mid-gait, 2 s into their best scripted
gait from results_extrahand_gaits.json (run extrahand_gaits.py first).  -> extrahand_candidates.png"""
import json
import numpy as np, mujoco, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from extrahand import build, CONFIGS, BASE

def shot(R, m, d, az, el, dist):
    cam = mujoco.MjvCamera(); cam.lookat[:] = (0, 0, 0.355); cam.distance, cam.azimuth, cam.elevation = dist, az, el
    R.update_scene(d, cam); return R.render()

cols = []
for cfg, c in ((k, CONFIGS[k]) for k in BASE):
    m = mujoco.MjModel.from_xml_string(build(cfg)); d = mujoco.MjData(m); R = mujoco.Renderer(m, 520, 520)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "obj_free"); oq, ov = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
    nf = len(c["tendons"]); d.ctrl[:nf] = 0.7; q0 = d.qpos[oq:oq+7].copy()
    for _ in range(400): mujoco.mj_step(m, d); d.qpos[oq:oq+7] = q0; d.qvel[ov:ov+6] = 0
    for _ in range(500): mujoco.mj_step(m, d)
    side = shot(R, m, d, 150, 12, 0.32)
    if m.nu > nf: d.ctrl[nf] = np.deg2rad(30)          # first swivel servo (f0, or the ring)
    for _ in range(750): mujoco.mj_step(m, d)
    sw = np.rad2deg([d.qpos[3 * i] for i in range(3)])
    up = shot(R, m, d, 90, 89, 0.26)                    # from below, along the palm normal
    cols.append((cfg, c, side, up, sw)); R.close()

fig, axs = plt.subplots(2, 5, figsize=(22, 10.6), dpi=90)
for k, (cfg, c, side, up, sw) in enumerate(cols):
    flex = "3 spools" if len(c["tendons"]) == 3 else "1 spool + whiffletree"
    axs[0, k].imshow(side); axs[0, k].set_title(f"{cfg}: {c['motors']} motor{'s' * (c['motors'] > 1)}\n{flex}, swivel {c['swivel']}", fontsize=12)
    axs[1, k].imshow(up); axs[1, k].set_title("from below, cmd f0 swivel +30°\nswivels = " + ", ".join(f"{s:+.0f}°" for s in sw), fontsize=11)
for ax in axs.flat: ax.axis("off")
plt.suptitle("extraHand hand — identical kinematics, five actuation cartridges (palm-down grasp of a 54 mm sphere)", fontsize=15)
plt.tight_layout(rect=(0, 0, 1, 0.95)); plt.savefig("extrahand.png"); print("wrote extrahand.png")
for cfg, c, _, _, sw in cols: print(cfg, "swivels after +30° command:", np.round(sw, 1))

# ── extended candidates, mid-gait ──
from extrahand_env import ExtraHandRotateEnv
from extrahand_gaits import gait
best = json.load(open("results_extrahand_gaits.json"))
cand = ("A9", "A6d", "A4c", "H3", "C1")
fig, axs = plt.subplots(2, len(cand), figsize=(22, 10.6), dpi=90)
for k, cfg in enumerate(cand):
    env = ExtraHandRotateEnv(cfg, max_steps=10**6); env.reset(seed=0); p = best[cfg]["best"]["params"]; act = gait(cfg, env, p)
    for t in range(40): _, _, _, _, info = env.step(act(t * env.dt))
    R = mujoco.Renderer(env.m, 520, 520)
    side, up = shot(R, env.m, env.d, 150, 12, 0.32), shot(R, env.m, env.d, 90, 89, 0.26); R.close()
    sw = np.rad2deg([env.d.qpos[3 * i] for i in range(3)])
    axs[0, k].imshow(side); axs[0, k].set_title(f"{cfg}: {CONFIGS[cfg]['motors']} motor{'s' * (CONFIGS[cfg]['motors'] > 1)}, swivel: {CONFIGS[cfg]['swivel']}", fontsize=12)
    axs[1, k].imshow(up); axs[1, k].set_title(f"from below, 2 s into best gait ({best[cfg]['best']['rate']:+.2f} rad/s)\nswivels = " + ", ".join(f"{v:+.0f}°" for v in sw), fontsize=11)
for ax in axs.flat: ax.axis("off")
plt.suptitle("extraHand extended candidates, mid-gait (same fingers and palm; mechanism changes per README)", fontsize=15)
plt.tight_layout(rect=(0, 0, 1, 0.95)); plt.savefig("extrahand_candidates.png"); print("wrote extrahand_candidates.png")
