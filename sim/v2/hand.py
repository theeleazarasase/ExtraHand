"""extraHand v2 in MuJoCo, built from the v2 CAD meshes. The same hand with two drives:
  L  linkage: the servo turns the proximal joint, the four-bar makes the distal joint follow
  T  tendon:  one cord curls both joints against return springs (moment-arm ratio 0.65), same peak joint torque
Palm down, as in the earlier extraHand studies. Lengths in m."""
import os, sys, math, numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); CAD = os.path.join(HERE, "..", "..", "cad", "v2_drum_retired"); sys.path.insert(0, os.path.abspath(CAD))
from params import *
MM = 1e-3; Z0 = .40; TAU = .35; F = ("f0", "f1", "f2")
_t = np.radians(np.arange(OPEN_DEG, CLOSE_DEG + .1, 2)); POLY = np.polyfit(_t, [q2(t) for t in _t], 4)[::-1]
K_P, K_D, REST, RATIO = .06, .20, -.3, .65

def build(drive="L", obj=("sphere", .027), mass=.075, objz=68.0, mu=.9, tors=.003, tau=TAU, lying=False, bend=0.0):
    A = "".join(f'<mesh name="{n}" file="{os.path.abspath(CAD)}/parts/{n}.stl" scale=".001 .001 .001"/>' for n in ("prox_n", "prox_p", "dist", "pad_prox", "pad_dist", "carrier", "servo", "frame", "base", "door", "accent_ring", "palm_pad"))
    fr = f'friction="{mu} {tors} .0001"'; low = f'friction="{min(mu, .45)} {tors} .0001"'; vis = 'contype="0" conaffinity="0" group="1" mass="0"'
    G, B, SA, I = 'rgba=".20 .21 .24 1"', 'rgba=".79 .59 .30 1"', 'rgba=".73 .65 .54 1"', 'rgba=".93 .91 .88 1"'
    fs = ""; act = ""; eq = ""; ten = ""
    for f, a in zip(F, ANGLES):
        e = f"0 0 {math.radians(a):.6f}"
        gm = lambda n, o, c, m, x: f'<geom type="mesh" mesh="{n}" pos="{-o[0]*MM:.5f} 0 {-o[1]*MM:.5f}" mass="{m}" {c} {x}/>'
        P2_ = P1 + [0, LP]
        sp = "" if drive == "L" else f'stiffness="{K_P}" springref="{REST}"'; sd = "" if drive == "L" else f'stiffness="{K_D}" springref="0"'
        fs += f'''<body name="{f}" euler="{e}"><geom type="mesh" mesh="carrier" {vis} {SA}/><geom type="mesh" mesh="servo" {vis} rgba=".08 .08 .09 1"/>
          <body name="{f}_p" pos="{P1[0]*MM} 0 {P1[1]*MM}"><joint name="{f}_p" axis="0 -1 0" range="{math.radians(OPEN_DEG):.4f} {math.radians(CLOSE_DEG + 6):.4f}" damping=".02" armature=".0005" {sp}/>
            {gm("prox_n", P1, G, .009, low)}{gm("prox_p", P1, G, .007, low)}{gm("pad_prox", P1, I, .001, fr)}
            <body name="{f}_d" pos="0 0 {LP*MM}"><joint name="{f}_d" axis="0 -1 0" range="{-.4 if drive == 'L' else 0} 1.5" damping=".01" armature=".0005" {sd}/>
              <body name="{f}_t" euler="0 {-math.radians(bend):.5f} 0">{gm("dist", P2_, G, .010, low)}{gm("pad_dist", P2_, I, .0015, fr + ' condim="4"')}</body></body></body></body>'''
        if drive == "L":
            eq += f'<joint joint1="{f}_d" joint2="{f}_p" polycoef="{" ".join(f"{v:.6f}" for v in POLY)}" solref=".004 1"/>'
            act += f'<position name="{f}" joint="{f}_p" kp="6" kv=".08" forcerange="{-tau} {tau}" ctrlrange="{math.radians(OPEN_DEG):.4f} {math.radians(CLOSE_DEG):.4f}"/>'
        else:
            ten += f'<fixed name="{f}"><joint joint="{f}_p" coef="1"/><joint joint="{f}_d" coef="{RATIO}"/></fixed>'
            act += f'<motor name="{f}" tendon="{f}" gear="{tau}" ctrlrange="0 1"/>'
    k, *s = obj
    og = {"sphere": lambda: f'type="sphere" size="{s[0]}"', "cyl": lambda: f'type="cylinder" size="{s[0]} {s[1]}"' + (' euler="0 1.5708 0"' if lying else ""), "box": lambda: f'type="box" size="{s[0]} {s[1]} {s[2]}"'}[k]()
    doors = "".join(f'<geom type="mesh" mesh="door" euler="0 0 {math.radians(120*i):.5f}" {vis} {G}/>' for i in range(3))
    return f'''<mujoco><compiler angle="radian" autolimits="true"/><option timestep=".002" integrator="implicitfast" cone="elliptic" impratio="5"/>
    <visual><global offwidth="1280" offheight="1280"/><quality shadowsize="4096"/></visual>
    <asset>{A}<texture type="skybox" builtin="gradient" rgb1=".96 .97 .98" rgb2=".80 .84 .90" width="256" height="256"/></asset>
    <default><geom solref=".008 1" solimp=".95 .99 .001"/></default><worldbody>
    <light pos=".3 -.4 1.2" dir="-.3 .4 -1" diffuse=".9 .9 .9"/><light pos="-.4 .2 .1" dir=".4 -.2 .4" diffuse=".4 .4 .45" castshadow="false"/>
    <body name="palm" pos="0 0 {Z0}" euler="{math.pi:.6f} 0 0"><geom name="palm" type="cylinder" size=".047 .002" pos="0 0 -.002" mass=".1" {low} rgba="0 0 0 0"/>
      <geom type="mesh" mesh="frame" {vis} {G}/><geom type="mesh" mesh="base" {vis} {G}/><geom type="mesh" mesh="accent_ring" {vis} {B}/><geom type="mesh" mesh="palm_pad" {vis} {I}/>{doors}{fs}</body>
    <body name="obj" pos="0 0 {Z0 - objz*MM:.4f}"><freejoint name="obj"/><geom name="obj" {og} mass="{mass}" {fr.replace(str(mu), str(min(mu, .5)), 1)} rgba=".95 .55 .12 1"/>
      <geom type="box" size=".012 .0015 .0015" pos="0 0 {-(s[0] if k == 'sphere' else s[-1]):.4f}" {vis} rgba=".1 .3 .1 1"/></body></worldbody>
    <contact>{"".join(f'<exclude body1="palm" body2="{f}_p"/>' for f in F)}</contact>
    <equality>{eq}</equality><tendon>{ten}</tendon><actuator>{act}</actuator></mujoco>'''

class Hand:
    def __init__(s, drive="L", **k):
        s.drive = drive; s.m = mujoco.MjModel.from_xml_string(build(drive, **k)); s.d = mujoco.MjData(s.m)
        s.o = s.m.body("obj").id; j = s.m.joint("obj"); s.oq, s.ov = int(j.qposadr[0]), int(j.dofadr[0]); s.palm = s.m.body("palm").id
        s.qp = [int(s.m.joint(f + "_p").qposadr[0]) for f in F]; s.qd = [int(s.m.joint(f + "_d").qposadr[0]) for f in F]
    def cmd(s, u):                                # u in [0, 1]: 0 open, 1 fully closed / full tension
        u = np.clip(u, 0, 1); s.d.ctrl[:] = math.radians(OPEN_DEG) + u * math.radians(CLOSE_DEG - OPEN_DEG) if s.drive == "L" else u
    def grasp(s, u=1.0, hold=.8, free=.8):
        d, m = s.d, s.m; mujoco.mj_resetData(m, d); q0 = d.qpos[s.oq:s.oq + 7].copy()
        for q in s.qp: d.qpos[q] = math.radians(OPEN_DEG if s.drive == "L" else -17)
        if s.drive == "L":
            for q in s.qd: d.qpos[q] = np.polyval(POLY[::-1], math.radians(OPEN_DEG))
        s.cmd(np.full(3, u))
        for _ in range(int(hold / .002)): mujoco.mj_step(m, d); d.qpos[s.oq:s.oq + 7] = q0; d.qvel[s.ov:s.ov + 6] = 0
        for _ in range(int(free / .002)): mujoco.mj_step(m, d)
        s.p0 = q0[:3].copy(); return float(np.linalg.norm(d.xpos[s.o] - q0[:3]))
