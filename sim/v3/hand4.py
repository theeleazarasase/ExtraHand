"""What does a fourth motor add? Same finger cartridge, same contact model as sim/v2, linkage drive only.
  3   three fingers at 120 deg (3 motors)          4   four fingers at 90 deg (4 motors)
  4T  four fingers, and one opposed pair can twist about the palm axis (5 motors: upper bound on what twist buys)"""
import os, sys, re, math, numpy as np, mujoco
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "v2"))
import hand as H
from hand import MM, Z0, POLY, OPEN_DEG, CLOSE_DEG
DX = {"3": 0.0, "4": 4.0, "4T": 4.0}                      # four cartridges need about 4 mm more radius to clear each other
ANG = {"3": tuple(H.ANGLES), "4": (45, 135, 225, 315), "4T": (45, 135, 225, 315)}
def model(kind, tau=.4375, **k):
    F, A = H.F, H.ANGLES; H.F = tuple(f"f{i}" for i in range(len(ANG[kind]))); H.ANGLES = ANG[kind]
    x = H.build("L", tau=tau, **k).replace("v2_drum_retired/parts", "hand/parts"); x = re.sub(r'<mesh name="(frame|base|door|accent_ring)"[^>]*/>', "", x); H.F, H.ANGLES = F, A
    for i, a in enumerate(ANG[kind]):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); tw = f'<joint name="tw{i}" axis="0 0 1" pos="{-DX[kind]*MM} 0 0" range="-.6 .6" damping=".02" armature=".002"/>' if kind == "4T" and i % 2 == 0 else ""
        x = re.sub(rf'(<body name="f{i}" )(euler="[^"]*">)', rf'\1pos="{DX[kind]*MM*c:.6f} {DX[kind]*MM*s:.6f} 0" \2{tw}', x)
    if kind == "4T": x = x.replace("</actuator>", "".join(f'<position name="tw{i}" joint="tw{i}" kp="8" kv=".15" forcerange="-.6 .6"/>' for i in (0, 2)) + "</actuator>")
    x = re.sub(r'<geom type="mesh"[^>]*contype="0"[^>]*/>', "", x); x = re.sub(r'<mesh name="(carrier|servo|frame|base|door|accent_ring|palm_pad)"[^>]*/>', "", x)
    return re.sub(r'(<body name="f\d" [^>]*>)', r'\1<inertial pos=".017 -.018 -.03" mass=".09" diaginertia="4e-5 4e-5 3e-5"/>', x)
class Hand4:
    def __init__(s, kind, dead=None, **k):
        s.kind, s.n, s.dead = kind, len(ANG[kind]), dead; s.m = mujoco.MjModel.from_xml_string(model(kind, **k)); s.d = mujoco.MjData(s.m)
        s.o = s.m.body("obj").id; j = s.m.joint("obj"); s.oq, s.ov = int(j.qposadr[0]), int(j.dofadr[0])
    def cmd(s, u, tw=0.):
        u = np.clip(np.array(u, float), 0, 1)
        if s.dead is not None: u[s.dead] = 0
        s.d.ctrl[:s.n] = np.minimum(math.radians(OPEN_DEG) + u * math.radians(CLOSE_DEG - OPEN_DEG), math.radians(68. if s.n == 3 else 54.))
        if s.kind == "4T": s.d.ctrl[s.n:] = tw
    def grasp(s, u, tw=0., hold=.6, free=.5):
        d, m = s.d, s.m; mujoco.mj_resetData(m, d); q0 = d.qpos[s.oq:s.oq + 7].copy(); t0 = math.radians(OPEN_DEG)
        for i in range(s.n): d.qpos[m.joint(f"f{i}_p").qposadr[0]] = t0; d.qpos[m.joint(f"f{i}_d").qposadr[0]] = np.polyval(POLY[::-1], t0)
        s.cmd(u, tw)
        for _ in range(int(hold / .002)): mujoco.mj_step(m, d); d.qpos[s.oq:s.oq + 7] = q0; d.qvel[s.ov:s.ov + 6] = 0
        for _ in range(int(free / .002)): mujoco.mj_step(m, d)
        return float(np.linalg.norm(d.xpos[s.o] - q0[:3]))
