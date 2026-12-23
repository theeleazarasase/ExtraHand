"""The hand in MuJoCo with STS3215 servos, shared by the live simulator, the fit and the grip tuning.
Servo: duty = clip(kp * error, +-limit), torque = stall * duty, less friction and speed losses. The servo's "torque limit" caps the
motor voltage, so it caps speed as well as torque. The numbers in START are typical values used for this servo, to be replaced by fit.py."""
import os, sys, re, json, math, numpy as np, mujoco
from collections import deque
HERE = os.path.dirname(os.path.abspath(__file__)); sys.dont_write_bytecode = True; sys.path.insert(0, os.path.join(HERE, "..", "..", "sim", "v3"))
from hand4 import model, ANG, POLY, OPEN_DEG, CLOSE_DEG
START = dict(kp=17.8, damping=.40, friction=.052, armature=.028, delay=.004)      # N m/rad, N m s/rad, N m, kg m2, s
STALL = 1.91; DT = .002                                                          # N m at 100 %, seller's figure for 7.4 V
OBJ = dict(ball=("sphere", .027), cube=("box", .020, .020, .020), can=("cyl", .025, .040))
class Hand:
    def __init__(s, n=3, servo=None, obj="ball", mu=.6, mass=.075, contact=True):
        s.n = n; k = str(n); x = model(k, obj=obj if isinstance(obj, tuple) else OBJ[obj or "ball"], mu=mu, mass=mass)
        x = re.sub(r'<position name="(f\d)" joint="(f\d_p)"[^>]*/>', r'<motor name="\1" joint="\2"/>', x); s.m = m = mujoco.MjModel.from_xml_string(x); s.d = mujoco.MjData(m)
        if not contact: m.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        s.jq = np.array([m.joint(f"f{i}_p").qposadr[0] for i in range(n)]); s.jd = np.array([m.joint(f"f{i}_d").qposadr[0] for i in range(n)]); s.jv = np.array([m.joint(f"f{i}_p").dofadr[0] for i in range(n)])
        s.o = m.body("obj").id; j = m.joint("obj"); s.oq, s.ov = int(j.qposadr[0]), int(j.dofadr[0]); s.q0 = s.d.qpos[s.oq:s.oq + 7].copy(); s.og = m.geom("obj").id; s.fg = {int(g): int(m.body(int(m.geom_bodyid[g])).name[1]) for g in range(m.ngeom) if m.body(int(m.geom_bodyid[g])).name.startswith("f")}
        s.present = obj is not None; s.pinned = True; s.set(servo or [START] * n); s.on = False; s.limit = np.full(n, 1.); s.speed = np.full(n, 1e3); s.duty = np.zeros(n); s.reset(0.)
    def set(s, P):
        P = P if isinstance(P, list) else [P] * s.n; s.P = P; s.kp = np.array([p["kp"] for p in P])
        for v, p in zip(s.jv, P): s.m.dof_damping[v] = p["damping"]; s.m.dof_frictionloss[v] = p["friction"]; s.m.dof_armature[v] = p["armature"]
    def reset(s, deg):
        th = np.broadcast_to(np.radians(deg), s.n).astype(float); mujoco.mj_resetData(s.m, s.d); s.d.qpos[s.jq] = th; s.d.qpos[s.jd] = np.polyval(POLY[::-1], th); s.goal = th.copy(); s.ramp = th.copy(); s.lag = [divmod(p["delay"] / DT, 1) for p in s.P]; s.q = [deque([a] * (int(k) + 2), maxlen=int(k) + 2) for a, (k, _) in zip(th, s.lag)]; s.pinned = True
    def step(s):
        d = s.d; q = d.qpos[s.jq]
        for i in range(s.n): s.q[i].append(s.goal[i])
        old = np.array([b[1] * (1 - f) + b[0] * f for b, (_, f) in zip(s.q, s.lag)])          # the delay can fall between two steps, so a fit can follow it smoothly
        if s.on: s.ramp += np.clip(old - s.ramp, -s.speed * DT, s.speed * DT); s.duty = np.clip(s.kp / STALL * (s.ramp - q), -s.limit, s.limit)
        else: s.ramp = q.copy(); s.duty = np.zeros(s.n)
        d.ctrl[:] = STALL * s.duty; mujoco.mj_step(s.m, d)
        if not s.present: d.qpos[s.oq:s.oq + 3] = 5., 5., 5.; d.qvel[s.ov:s.ov + 6] = 0
        elif s.pinned: d.qpos[s.oq:s.oq + 7] = s.q0; d.qvel[s.ov:s.ov + 6] = 0
    def deg(s): return np.degrees(s.d.qpos[s.jq])
    def vel(s): return np.degrees(s.d.qvel[s.jv])
    def ball(s, r):
        """put a ball of radius r (m) between the fingers, or None for nothing"""
        s.present = r is not None
        if r: s.m.geom_size[s.og, 0] = r; s.m.geom_rbound[s.og] = r; s.m.geom_aabb[s.og, 3:] = r
    def touching(s): return {s.fg[g] for c in s.d.contact for a, g in (c.geom, c.geom[::-1]) if a == s.og and int(g) in s.fg}
    def slip(s): return float(np.linalg.norm(s.d.qpos[s.oq:s.oq + 3] - s.q0[:3]))
def load_servo(path, n):
    P = json.load(open(path))["fingers"]; assert len(P) == n, f"{path} is for {len(P)} fingers, this hand has {n}"; return P
