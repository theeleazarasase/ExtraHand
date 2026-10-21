"""
Palm-down continuous z-rotation task for the extraHand hand (CORL plan §3), gymnasium API.

  env = ExtraHandRotateEnv(cfg="A6")      # any of A6 / A4 / A3 / A2 / A1
  obs, info = env.reset(seed=0); obs, r, terminated, truncated, info = env.step(env.action_space.sample())

Action  one value per motor in [-1, 1], absolute targets, mapped by extrahand.Drive:
        flexion spool i -> tendon command (a+1)/2 in [0, 1];  swivel servo -> a * 40°
        A9: per-joint position targets; A6d: 6 tendon commands; A4c: 3 tendons + ring speed
        (clutches engage while a tendon command > 0.5); H3: 3 tendons; C1: one camshaft speed.
Obs     hand qpos (9), hand qvel (9, x0.1), previous action (nu), object position relative to
        the start of the episode (3, x10), object quaternion (4), object angular velocity (3),
        touch on each distal then each proximal link (6, x0.2). Privileged object state is included for sim training; drop it
        (keep proprioception + history) for a HORA-style deployable policy.
Reward  clip(ω · n_palm, ±w_clip)  -  drop_penalty on the step the object is dropped.
        ω = object angular velocity (world), n_palm = palm normal (world -z: positive = counter-
        clockwise seen looking along the palm normal, i.e. from above).
Episode ends when the object moves > drop_dist from its grasped position (terminated) or after
max_steps (truncated). With max_tilt_deg set, it also ends (terminated, info["tilted"]) when the
object's axis tips more than that from the palm normal.
Info    rotation: integral of ω·n_palm (counts tumbling too); twist: rotation about the palm normal
        from the swing-twist split of the object's orientation change (rad, unwrapped); tilt: angle
        (deg) between the object's start axis along the palm normal and that axis now; drift:
        distance (m) of the object centre from its grasped position. A controlled rotation has
        twist close to rotation and a small tilt.
Every episode starts from a settled palm-down grasp (tendons at 0.7,
swivels at 0) with a small random object offset.
"""
import numpy as np, mujoco, gymnasium as gym
from gymnasium import spaces
from extrahand import build, Drive

PALM_N = np.array([0, 0, -1.0])
GRASP_FLEX = 0.7


class ExtraHandRotateEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 20}

    def __init__(self, cfg="A6", obj="sphere", obj_r=0.027, obj_m=0.075, friction=1.0,
                 control_hz=20, max_steps=400, drop_penalty=10.0, w_clip=1.0, drop_dist=0.03,
                 max_tilt_deg=None, render_mode=None):
        self.cfg, self.render_mode = cfg, render_mode
        self.m = mujoco.MjModel.from_xml_string(build(cfg, obj, obj_r, obj_m, friction))
        self.d = mujoco.MjData(self.m)
        self.drive = Drive(cfg, self.m); self.nflex = self.drive.nflex; self.nu = self.drive.n_action
        self.substeps = int(round(1.0 / (control_hz * self.m.opt.timestep)))
        self.dt = self.substeps * self.m.opt.timestep
        self.max_steps, self.drop_penalty, self.w_clip, self.drop_dist = max_steps, drop_penalty, w_clip, drop_dist
        self.max_tilt = max_tilt_deg
        jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "obj_free")
        self.oq, self.ov = self.m.jnt_qposadr[jid], self.m.jnt_dofadr[jid]
        self.obj = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "obj")
        self.touch = [self.m.sensor_adr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SENSOR, n)]   # sensordata
                      for n in [f"touch_f{i}" for i in range(3)] + [f"touch_f{i}_prox" for i in range(3)]]   # addresses
        self.action_space = spaces.Box(-1, 1, (self.nu,), np.float32)
        nobs = 9 + 9 + self.nu + 3 + 4 + 3 + 6
        self.observation_space = spaces.Box(-np.inf, np.inf, (nobs,), np.float32)
        self.a_grasp = self.drive.grasp_action(GRASP_FLEX)
        self._settle()
        self._renderer = None

    # ── grasp the object once; every reset restores this state ──
    def _settle(self):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d); q0 = d.qpos[self.oq:self.oq+7].copy()
        mujoco.mj_forward(m, d); self.drive.reset(d); self._apply(self.a_grasp)
        for _ in range(400):
            mujoco.mj_step(m, d); d.qpos[self.oq:self.oq+7] = q0; d.qvel[self.ov:self.ov+6] = 0
        for _ in range(600): mujoco.mj_step(m, d)
        self.eq0 = m.eq_data.copy()                      # A4c clutch offsets live in the model
        self.spec_state = mujoco.mjtState.mjSTATE_INTEGRATION
        self.s0 = np.zeros(mujoco.mj_stateSize(m, self.spec_state))
        mujoco.mj_getState(m, d, self.s0, self.spec_state)

    def _apply(self, a):
        self.drive.apply(self.d, a, getattr(self, "dt", 0.0))

    def _omega(self):
        v = np.zeros(6); mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_BODY, self.obj, v, 0)
        return v[:3]                                     # world-frame angular velocity

    def _twist_tilt(self):
        """(twist about the palm normal in rad, wrapped; tilt in deg) since reset."""
        q0inv, q = np.zeros(4), np.zeros(4)
        mujoco.mju_negQuat(q0inv, self.q0); mujoco.mju_mulQuat(q, self.d.xquat[self.obj], q0inv)   # world-frame change
        twist = 2 * np.arctan2(q[1:] @ PALM_N, q[0])
        R = np.zeros(9); mujoco.mju_quat2Mat(R, q)
        tilt = np.degrees(np.arccos(np.clip(PALM_N @ R.reshape(3, 3) @ PALM_N, -1, 1)))
        return twist, tilt

    def _obs(self):
        d = self.d
        return np.concatenate([d.qpos[:9], 0.1 * d.qvel[:9], self.prev_a,
                               10 * (d.xpos[self.obj] - self.p0), d.xquat[self.obj], self._omega(),
                               0.2 * d.sensordata[self.touch]]).astype(np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_setState(self.m, self.d, self.s0, self.spec_state)
        self.m.eq_data[:] = self.eq0; self.drive.reset(self.d)
        self.d.qpos[self.oq:self.oq+2] += self.np_random.uniform(-0.001, 0.001, 2)
        mujoco.mj_forward(self.m, self.d)
        self.p0 = self.d.xpos[self.obj].copy()
        self.prev_a = self.a_grasp.copy(); self._apply(self.prev_a)
        self.t, self.rot = 0, 0.0
        self.q0 = self.d.xquat[self.obj].copy(); self.twist, self._tw_prev = 0.0, 0.0
        return self._obs(), {}

    def step(self, action):
        a = np.asarray(action, np.float32)
        self._apply(a)
        w = 0.0
        for _ in range(self.substeps):
            mujoco.mj_step(self.m, self.d); w += self._omega() @ PALM_N
        w /= self.substeps
        self.prev_a, self.t = np.clip(a, -1, 1), self.t + 1
        self.rot += w * self.dt
        drift = float(np.linalg.norm(self.d.xpos[self.obj] - self.p0))
        dropped = drift > self.drop_dist
        tw, tilt = self._twist_tilt()
        self.twist += (tw - self._tw_prev + np.pi) % (2 * np.pi) - np.pi; self._tw_prev = tw
        tilted = self.max_tilt is not None and tilt > self.max_tilt
        r = float(np.clip(w, -self.w_clip, self.w_clip)) - (self.drop_penalty if dropped else 0.0)
        info = dict(omega=w, rotation=self.rot, twist=self.twist, tilt=tilt, drift=drift,
                    dropped=dropped, tilted=tilted)
        done = dropped or tilted
        return self._obs(), r, done, (self.t >= self.max_steps) and not done, info

    def render(self):
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.m, 480, 480)
            self._cam = mujoco.MjvCamera(); self._cam.lookat[:] = (0, 0, 0.36)
            self._cam.distance, self._cam.azimuth, self._cam.elevation = 0.3, 120, 35   # from below
        self._renderer.update_scene(self.d, self._cam); return self._renderer.render()

    def close(self):
        if self._renderer is not None: self._renderer.close(); self._renderer = None
