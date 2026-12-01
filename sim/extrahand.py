"""
extraHand hand — parametric MuJoCo model (docs/CORL_PLATFORM_PLAN.md §2).

Three identical fingers at 120° on a Ø80 mm palm, no thumb. Per finger:
  swivel  (rotation about the palm normal at the finger base, ±40°)
  proximal + distal flexion (45 / 35 mm links), curled by ONE tendon with elastic return
The tendon model is the Model O twin's (twin.py): a fixed tendon over prox+dist with
moment-arm ratio R_RATIO, torsion springs on the joints, a motor on the tendon.

The five actuation cartridges change ONLY the tendon/actuator coupling; the kinematic tree,
joint list and qpos layout are identical in every configuration:

  A6  6 motors  3 independent flexion spools   3 independent swivel servos
  A4  4 motors  3 independent flexion spools   1 swivel servo + ring gear (all swivel together)
  A3  3 motors  3 independent flexion spools   swivel locked
  A2  2 motors  1 spool + whiffletree          1 swivel servo + ring gear
  A1  1 motor   1 spool + whiffletree          swivel locked

Extended candidates (proposal designs; same fingers and palm, mechanism changes noted):
  A9   9 motors  every joint position-driven (no underactuation): sim-only ceiling (DG-3F/ORCA-like)
  A6d  6 motors  two tendons per finger routed either side of the swivel axis; their sum curls the
                 finger, their difference swivels it against a centring spring (Amazing Hand-style
                 differential drive, tendon version)
  A4c  4 motors  3 spools + one continuously turning ring; each swivel couples to the ring through a
                 clutch that engages while that finger's tendon is tight; a spring returns a released
                 swivel (mechanism-assisted gait). Clutch rule lives in Drive.
  H3   3 motors  one tendon per finger also crosses the swivel; a preloaded spring holds the swivel on
                 its stop until the finger is blocked by contact, then extra tension swivels it
                 (contact-triggered swivel: each finger is a one-motor "leg")
  C1   1 motor   H3 fingers, the three tendons driven 120° apart by one camshaft (gait in hardware).
                 Cam profile lives in Drive.

Hardware build (Dec 2026):
  L3S  3 motors  built from the CAD meshes (assets/l3s, written by export_l3s_cad.py; see l3s_cad()).
                 Linkage fingers (cad/linkfinger.py): a push rod and four-bar couple distal to proximal
                 (q_dist = poly(q_prox), fitted to the CAD kinematics), no joint springs; swivels keyed at
                 0; one FEETECH STS3215 per finger through a scotch yoke, run in current-limited position
                 mode, modelled as a position servo on the proximal joint with a torque limit at the
                 0.35 N·m the drive was sized for (cad/l3s_margins.py). Proximal pin 23 mm (tendon: 12).

Frames: the palm body is flipped (palm normal = palm-frame +z = world -z), so the hand hangs
palm-down. Fingers extend along palm +z; flexion curls the tip toward the palm axis.

  python extrahand.py            # writes models/extrahand_<cfg>.xml for every config and prints a summary
"""
import os, numpy as np, mujoco

MM = 1e-3

# ── geometry (mm) ──
PALM_R      = 40.0      # Ø80 palm
PALM_T      = 15.0      # palm disc thickness
BASE_R      = 35.0      # swivel axis radius (finger base pivot); straight fingers clear a Ø54 sphere
PIN_H       = 12.0      # flexion pin below the palm face
L_PROX      = 45.0
L_DIST      = 35.0
LINK_R      = 7.0       # pad capsule radius (link + silicone pad)
TIP_R       = 7.5       # fingertip pad sphere
FINGER_ANG  = (90.0, 210.0, 330.0)   # deg, finger directions in the palm frame
HANG_Z      = 0.40      # world height of the palm face (bench stand, palm down)

# ── mechanism (same model as the Model O twin; tune against the real hand) ──
K_PROX, K_DIST = 0.06, 0.20   # N·m/rad elastic return (distal stiffer -> proximal closes first)
R_RATIO        = 0.65         # distal/proximal tendon moment-arm ratio
PROX_REST      = -0.3         # proximal spring rest angle (rad, <0 = splayed open). A straight rest pose leaves
                              # 1 mm to the sphere and a relocating finger drags it back (found by extrahand_gaits.py)
TAU_MAX        = 0.35         # flexion motor: max proximal joint torque per finger, N·m
SWIVEL_RANGE   = np.deg2rad(40)
SWIVEL_KP, SWIVEL_KV, SWIVEL_TAU = 1.5, 0.03, 0.4   # XL330 position servo through the swivel gear
PROX_LO        = min(0.0, PROX_REST - 0.1)   # proximal joint lower limit (rad)
PAD_FRICTION   = 1.2          # cast silicone
LINK_DENSITY   = 700          # PETG at partial infill, kg/m^3

# ── extended candidates ──
A9_KP, A9_KV, A9_TAU = 1.0, 0.02, 0.4          # A9: per-joint position servos
A9_PROX_CLOSED, A9_DIST_GAIN = 0.15, 1.3       # A9: joint targets for a full tendon-equivalent command (rad)
K_SW_DIFF, C_DIFF    = 0.3, 1.0                # A6d: swivel centring spring; tendon moment arm on the swivel (x prox)
K_SW_RET, SW_RET_REF = 0.15, 0.6               # A4c: swivel return spring and its rest angle (rad)
CLUTCH_T, RING_SPEED = 0.5, 2.0                # A4c: clutch engages above this tendon command; ring speed limit rad/s
CLUTCH_TRIP, CLUTCH_LATCH = 0.08, 0.2          # A4c: trips this close to the -40° stop; re-latches only within this of the return rest
K_SW_H, C_H, H_PRELOAD = 0.15, 1.0, 1.6        # H3/C1: swivel spring, swivel moment arm, preload (rad past the +40° stop)
CAM_RATE = 2 * np.pi                           # C1: max camshaft speed, rad/s
CAM_PROFILE = dict(stance=0.7, t0=0.75, t1=1.0, tsw=0.45)   # C1 cam lobe (tuned on H3 by extrahand_gaits.py)

# ── L3S (linkage fingers, STS3215) ──
L3S_PIN_H      = 23.0                          # mm, proximal pin above the palm face (LF["H"] in the CAD)
L3S_POLY       = (0.000193, 1.072878, -0.006738, -0.078468, 0.031311)   # q_dist(q_prox), rad; quartic fit to
                                               # extrahand_linkfinger.kin over -10..90° (max error 0.03°)
L3S_OPEN, L3S_CLOSE = np.deg2rad(-10), 1.2     # proximal target range (rad); -10° is the open end of the stroke
L3S_KP, L3S_KV, L3S_TAU = 4.0, 0.05, 0.35      # position servo on the proximal joint; torque limit (N·m)

L3S_ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "l3s")   # export_l3s_cad.py
PETG_PART, TPU_PAD, LINK_FRICTION = 700, 1200, 0.5      # kg/m^3 (PETG at partial infill, TPU pads); PETG friction

FINGERS = ("f0", "f1", "f2")

# tendons: list of spool groups (fingers on one spool share it through a whiffletree)
# swivel: "independent" | "ring" (one servo, ring gear, all fingers swivel the same way) | "locked"
CONFIGS = {
    "A6": dict(motors=6, tendons=[["f0"], ["f1"], ["f2"]], swivel="independent"),
    "A4": dict(motors=4, tendons=[["f0"], ["f1"], ["f2"]], swivel="ring"),
    "A3": dict(motors=3, tendons=[["f0"], ["f1"], ["f2"]], swivel="locked"),
    "A2": dict(motors=2, tendons=[["f0", "f1", "f2"]],     swivel="ring"),
    "A1": dict(motors=1, tendons=[["f0", "f1", "f2"]],     swivel="locked"),
    # extended candidates (kind selects the drive; tendon kinds above default to "tendon")
    "A9":  dict(motors=9, kind="direct",       tendons=[],                     swivel="independent"),
    "A6d": dict(motors=6, kind="differential", tendons=[],                     swivel="differential"),
    "A4c": dict(motors=4, kind="clutch",       tendons=[["f0"], ["f1"], ["f2"]], swivel="clutch"),
    "H3":  dict(motors=3, kind="helix",        tendons=[["f0"], ["f1"], ["f2"]], swivel="contact"),
    "C1":  dict(motors=1, kind="cam",          tendons=[["f0"], ["f1"], ["f2"]], swivel="contact"),
    # hardware build: linkage fingers on three STS3215 servos
    "L3S": dict(motors=3, kind="linkage",      tendons=[],                     swivel="locked"),
}
BASE = ("A6", "A4", "A3", "A2", "A1")   # the cartridge ladder of the plan
kind_of = lambda cfg: CONFIGS[cfg].get("kind", "tendon")


def swivel_spring(cfg):
    """(stiffness, springref) of the swivel joint for a config (0 = free swivel)."""
    k = kind_of(cfg)
    if k == "differential": return K_SW_DIFF, 0.0
    if k == "clutch":       return K_SW_RET, SW_RET_REF
    if k in ("helix", "cam"): return K_SW_H, SWIVEL_RANGE + H_PRELOAD
    return 0.0, 0.0



def finger(name, ang_deg, sw_k=0.0, sw_ref=0.0, linkage=False):
    a = np.deg2rad(ang_deg)
    PIN_H = L3S_PIN_H if linkage else globals()["PIN_H"]
    prox_j = (f'range="{L3S_OPEN:.3f} 1.6" damping="0.02"' if linkage else
              f'range="{PROX_LO:.3f} 1.6" stiffness="{K_PROX}" springref="{PROX_REST}" damping="0.01"')
    dist_j = 'range="-0.3 1.7" damping="0.01"' if linkage else f'range="0 1.6" stiffness="{K_DIST}" damping="0.005"'
    x, y = BASE_R * np.cos(a) * MM, BASE_R * np.sin(a) * MM
    # local frame: +x radially outward, +z along the finger (palm normal); flexion about -y curls toward -x
    return f'''
      <body name="{name}_base" pos="{x:.5f} {y:.5f} 0" euler="0 0 {a:.5f}">
        <joint name="{name}_sw" type="hinge" axis="0 0 1" range="{-SWIVEL_RANGE:.4f} {SWIVEL_RANGE:.4f}" damping="0.05" armature="0.002"{f' stiffness="{sw_k}" springref="{sw_ref:.4f}"' if sw_k else ""}/>
        <geom class="link" type="cylinder" pos="0 0 {0.5*PIN_H*MM:.4f}" size="0.009 {0.5*PIN_H*MM:.4f}" rgba=".30 .30 .33 1"/>
        <body name="{name}_prox" pos="0 0 {PIN_H*MM:.4f}">
          <joint name="{name}_prox" axis="0 -1 0" {prox_j} armature="0.0005"/>
          <geom class="link" type="capsule" fromto="0 0 0.006 0 0 {(L_PROX-6)*MM:.4f}" size="{LINK_R*MM:.4f}" rgba=".93 .93 .90 1"/>
          <site name="{name}_ppad" type="capsule" fromto="0 0 0.006 0 0 {(L_PROX-6)*MM:.4f}" size="{(LINK_R+1.5)*MM:.4f}" rgba="0 0 0 0"/>
          <body name="{name}_dist" pos="0 0 {L_PROX*MM:.4f}">
            <joint name="{name}_dist" axis="0 -1 0" {dist_j} armature="0.0005"/>
            <geom class="link" type="capsule" fromto="0 0 0.005 0 0 {(L_DIST-TIP_R)*MM:.4f}" size="{LINK_R*MM:.4f}" rgba=".93 .93 .90 1"/>
            <geom class="tip" type="sphere" pos="-0.001 0 {(L_DIST-TIP_R)*MM:.4f}" size="{TIP_R*MM:.4f}"/>
            <site name="{name}_tip" pos="-0.004 0 {(L_DIST-3)*MM:.4f}" size="0.002" rgba="1 .7 .1 1"/>
            <site name="{name}_pad" type="capsule" fromto="0 0 0.003 0 0 {(L_DIST-TIP_R)*MM:.4f}" size="{(TIP_R+1.5)*MM:.4f}" rgba="0 0 0 0"/>
          </body>
        </body>
      </body>'''


def l3s_cad():
    """MJCF pieces for L3S from the exported CAD meshes (assets/l3s). Returns dict(asset, palm, fingers, aux, eq).
    Fingers keep the joint layout of every other config (sw, prox, dist per finger); the drive train (coupler,
    slider and rod, drive link, crank, pusher) follows the proximal angle through the CAD-fitted polynomials as
    visual-only bodies placed after the fingers."""
    import json
    J = json.load(open(os.path.join(L3S_ASSETS, "l3s_cad.json"))); mm = lambda v: " ".join(f"{x * MM:.6f}" for x in v)
    asset = f'<mesh name="l3s_{{}}" file="{L3S_ASSETS}/{{}}.stl" scale="0.001 0.001 0.001"/>'
    names = [p_[:-4] for p_ in (v["file"] for v in J["parts"].values())]
    A = "".join(asset.format(n, n) for n in names)
    vis = 'contype="0" conaffinity="0" group="1"'
    palm = (f'<geom name="palm" type="mesh" mesh="l3s_palm" rgba=".93 .93 .90 .22" density="{PETG_PART}"/>'
            f'<geom type="mesh" mesh="l3s_mount" rgba=".35 .35 .38 1" {vis} mass="0"/>'
            f'<geom type="mesh" mesh="l3s_cage_L3S" rgba=".80 .80 .78 1" {vis} mass="0"/>'
            + "".join(f'<geom type="mesh" mesh="l3s_drive_fixed_{k}" rgba=".12 .12 .13 1" {vis} mass="0"/>' for k in range(3)))
    H, LP = J["H"], J["LP"]; fingers, aux, eq = "", "", []
    tiny = '<inertial pos="0 0 0" mass="1e-4" diaginertia="1e-9 1e-9 1e-9"/>'
    for k, (f, a_deg) in enumerate(zip(FINGERS, J["angles"])):
        a = np.deg2rad(a_deg); x, y = J["BASE_R"] * np.cos(a) * MM, J["BASE_R"] * np.sin(a) * MM
        fingers += f'''
      <body name="{f}_base" pos="{x:.5f} {y:.5f} 0" euler="0 0 {a:.5f}">
        <joint name="{f}_sw" type="hinge" axis="0 0 1" range="{-SWIVEL_RANGE:.4f} {SWIVEL_RANGE:.4f}" damping="0.05" armature="0.002"/>
        <geom type="mesh" mesh="l3s_base_L" rgba=".93 .93 .90 1" density="{PETG_PART}" friction="{LINK_FRICTION} 0.02 0.001"/>
        <geom type="mesh" mesh="l3s_swivel_gear" rgba=".85 .55 .15 1" {vis} mass="0"/>
        <body name="{f}_prox" pos="0 0 {H * MM:.4f}">
          <joint name="{f}_prox" axis="0 -1 0" range="{L3S_OPEN:.3f} 1.6" damping="0.02" armature="0.0005"/>
          <geom type="mesh" mesh="l3s_prox_L" rgba=".93 .93 .90 1" density="{PETG_PART}" friction="{LINK_FRICTION} 0.02 0.001"/>
          <geom type="mesh" mesh="l3s_prox_pad_L" class="tip" density="{TPU_PAD}"/>
          <site name="{f}_ppad" type="box" pos="-0.0085 0 0.013" size="0.003 0.007 0.006" rgba="0 0 0 0"/>
          <body name="{f}_dist" pos="0 0 {LP * MM:.4f}">
            <joint name="{f}_dist" axis="0 -1 0" range="-0.3 1.7" damping="0.01" armature="0.0005"/>
            <geom type="mesh" mesh="l3s_dist_L" rgba=".93 .93 .90 1" density="{PETG_PART}" friction="{LINK_FRICTION} 0.02 0.001"/>
            <geom type="mesh" mesh="l3s_dist_pad_L" class="tip" density="{TPU_PAD}"/>
            <site name="{f}_tip" pos="-0.006 0 0.033" size="0.002" rgba="1 .7 .1 1"/>
            <site name="{f}_pad" type="box" pos="-0.007 0 0.0218" size="0.003 0.007 0.011" rgba="0 0 0 0"/>
          </body>
        </body>
      </body>'''
        B0, S0 = J["B0"], J["S0"]; lvl = J["levels"][k]
        aux += f'''
      <body name="a{k}_station" pos="{x:.5f} {y:.5f} 0" euler="0 0 {a:.5f}">
        {tiny}
        <body name="a{k}_coupler" pos="{mm([B0[0], 0, B0[1]])}">{tiny}<joint name="a{k}_coupler" axis="0 -1 0"/>
          <geom type="mesh" mesh="l3s_coupler_L" rgba=".70 .72 .75 1" {vis} mass="0"/></body>
        <body name="a{k}_slider">{tiny}<joint name="a{k}_slider" type="slide" axis="0 0 1"/>
          <geom type="mesh" mesh="l3s_slider_L" rgba=".70 .72 .75 1" {vis} mass="0"/>
          <geom type="mesh" mesh="l3s_steel_rod_L" rgba=".60 .62 .66 1" {vis} mass="0"/>
          <body name="a{k}_drivelink" pos="{mm([S0[0], 0, S0[1]])}">{tiny}<joint name="a{k}_drivelink" axis="0 -1 0"/>
            <geom type="mesh" mesh="l3s_drivelink_L" rgba=".70 .72 .75 1" {vis} mass="0"/></body>
        </body>
        <body name="a{k}_crank" pos="0 0 {lvl * MM:.4f}">{tiny}<joint name="a{k}_crank" axis="1 0 0"/>
          <geom type="mesh" mesh="l3s_crank_{k}" rgba=".85 .55 .15 1" {vis} mass="0"/></body>
        <body name="a{k}_pusher">{tiny}<joint name="a{k}_pusher" type="slide" axis="0 0 1"/>
          <geom type="mesh" mesh="l3s_pusher_{k}" rgba=".80 .80 .78 1" {vis} mass="0"/></body>
      </body>'''
        pc = lambda n: " ".join(f"{v:.6f}" for v in J["poly"][n])
        eq += [f'<joint name="link_{f}" joint1="{f}_dist" joint2="{f}_prox" polycoef="{pc("dist")}" solref="0.004 1"/>',
               f'<joint joint1="{f}_sw" polycoef="0 0 0 0 0" solref="0.004 1"/>']
        eq += [f'<joint joint1="a{k}_{n}" joint2="{f}_prox" polycoef="{pc(src)}" solref="0.004 1"/>'
               for n, src in (("coupler", "coupler"), ("slider", "slider"), ("drivelink", "drivelink"), ("crank", "crank"), ("pusher", "slider"))]
    return dict(asset=A, palm=palm, fingers=fingers, aux=aux, eq=eq)


def build(cfg="A6", obj="sphere", obj_r=0.027, obj_m=0.075, friction=1.0, obj_z=None):
    """MJCF string for one actuation configuration. Default object: 54 mm, 75 g tangerine."""
    c = CONFIGS[cfg]
    kind = kind_of(cfg)
    cad = l3s_cad() if kind == "linkage" else None
    fingers = cad["fingers"] if cad else "".join(finger(n, a, *swivel_spring(cfg)) for n, a in zip(FINGERS, FINGER_ANG))
    pin_h = L3S_PIN_H if kind == "linkage" else PIN_H

    # flexion: one fixed tendon per spool. A whiffletree over n fingers averages their tendon
    # excursions (coef 1/n) and splits the spool force n ways; the single-spool cartridge uses an
    # n-times smaller spool radius (gear n*TAU_MAX) so each finger sees the same max torque as A6/A4/A3.
    # H3/C1 tendons also cross the swivel (moment arm C_H), driving it toward -40°.
    tend, act, eq, ring = [], [], [], ""
    for i, grp in enumerate(c["tendons"]):
        n = len(grp)
        sw = "".join(f'<joint joint="{f}_sw" coef="{-C_H:.6f}"/>' for f in grp) if kind in ("helix", "cam") else ""
        js = "".join(f'<joint joint="{f}_prox" coef="{1/n:.6f}"/><joint joint="{f}_dist" coef="{R_RATIO/n:.6f}"/>'
                     for f in grp)
        tend.append(f'<fixed name="t{i}">{sw}{js}</fixed>')
        act.append(f'<motor name="a_flex{i}" tendon="t{i}" gear="{n*TAU_MAX:.4f}" ctrlrange="0 1"/>')

    servo = (f'kp="{SWIVEL_KP}" kv="{SWIVEL_KV}" forcerange="{-SWIVEL_TAU} {SWIVEL_TAU}" '
             f'ctrlrange="{-SWIVEL_RANGE:.4f} {SWIVEL_RANGE:.4f}"')
    if kind == "direct":
        for f in FINGERS:
            act.append(f'<position name="a_sw_{f}" joint="{f}_sw" {servo}/>')
            for j, lo in (("prox", PROX_LO), ("dist", 0.0)):   # same range as the joint, so the
                act.append(f'<position name="a_{f}_{j}" joint="{f}_{j}" kp="{A9_KP}" kv="{A9_KV}" '   # finger can open
                           f'forcerange="{-A9_TAU} {A9_TAU}" ctrlrange="{lo:.3f} 1.6"/>')          # to its spring rest
    elif kind == "differential":
        for f in FINGERS:
            for side, sg in (("a", 1), ("b", -1)):
                tend.append(f'<fixed name="t_{f}{side}"><joint joint="{f}_sw" coef="{sg*C_DIFF:.6f}"/>'
                            f'<joint joint="{f}_prox" coef="1"/><joint joint="{f}_dist" coef="{R_RATIO}"/></fixed>')
                act.append(f'<motor name="a_{f}{side}" tendon="t_{f}{side}" gear="{TAU_MAX}" ctrlrange="0 1"/>')
    elif kind == "clutch":
        ring = ('<body name="ring" pos="0 0 -0.004"><joint name="ring" type="hinge" axis="0 0 1" damping="0.01" armature="0.001"/>'
                '<geom type="cylinder" size="0.03 0.002" contype="0" conaffinity="0" mass="0.02" rgba=".8 .6 .2 1"/></body>')
        # geared, non-backdrivable ring motor: speed command integrated into a position target (Drive)
        act.append('<position name="a_ring" joint="ring" kp="5" kv="0.1" forcerange="-1 1" ctrllimited="false"/>')
        eq += [f'<joint name="clutch_{f}" joint1="{f}_sw" joint2="ring" polycoef="0 1 0 0 0" solref="0.004 1"/>' for f in FINGERS]
    elif kind in ("helix", "cam"):
        pass                                    # swivel driven only through the tendon
    elif kind == "linkage":                     # four-bar couples distal to proximal; servo on the proximal joint
        eq += cad["eq"]
        act += [f'<position name="a_{f}" joint="{f}_prox" kp="{L3S_KP}" kv="{L3S_KV}" forcerange="{-L3S_TAU} {L3S_TAU}" '
                f'ctrlrange="{L3S_OPEN:.4f} {L3S_CLOSE:.4f}"/>' for f in FINGERS]
    elif c["swivel"] == "independent":
        act += [f'<position name="a_sw_{f}" joint="{f}_sw" {servo}/>' for f in FINGERS]
    elif c["swivel"] == "ring":
        act.append(f'<position name="a_sw_ring" joint="f0_sw" {servo}/>')
        eq += [f'<joint joint1="{f}_sw" joint2="f0_sw" polycoef="0 1 0 0 0" solref="0.004 1"/>' for f in FINGERS[1:]]
    else:  # locked: joint stays in the model (identical kinematics) but is held at 0
        eq += [f'<joint joint1="{f}_sw" polycoef="0 0 0 0 0" solref="0.004 1"/>' for f in FINGERS]

    if obj == "sphere":
        og = f'<geom name="obj" type="sphere" size="{obj_r}" mass="{obj_m}" rgba=".95 .55 .12 1"/>'
    elif obj == "cylinder":
        og = f'<geom name="obj" type="cylinder" size="{obj_r} {obj_r}" mass="{obj_m}" rgba=".95 .55 .12 1"/>'
    else:
        raise ValueError(obj)
    # object centre in world: below the palm, about level with the proximal/distal knuckle
    oz = HANG_Z - (obj_z if obj_z is not None else (pin_h + L_PROX - 8) * MM)
    # mark on the object so rotation is visible in renders
    mark = f'<geom type="box" size="{0.6*obj_r:.4f} 0.002 0.002" pos="0 0 {-obj_r:.4f}" contype="0" conaffinity="0" mass="0" rgba=".1 .4 .1 1"/>'

    return f'''<mujoco model="extrahand_{cfg}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="5"/>
  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/></visual>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1=".86 .86 .84" rgb2=".80 .80 .78" width="300" height="300"/>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".95 .95 .96" rgb2=".70 .74 .80" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="8 8"/>
    {cad["asset"] if cad else ""}
  </asset>
  <default>
    <geom friction="{friction} 0.02 0.001" solref="0.008 1" solimp="0.95 0.99 0.001"/>
    <default class="link"><geom density="{LINK_DENSITY}" friction="{PAD_FRICTION} 0.02 0.001"/></default>
    <default class="tip"><geom density="{LINK_DENSITY}" friction="{PAD_FRICTION} 0.02 0.001" condim="4" rgba=".16 .30 .70 1"/></default>
  </default>

  <worldbody>
    <light pos="0.3 -0.3 1.2" dir="-0.3 0.3 -1" diffuse=".8 .8 .8" castshadow="true"/>
    <light pos="-0.4 0.2 0.1" dir="0.4 -0.2 0.5" diffuse=".4 .4 .4" castshadow="false"/>
    <geom name="floor" type="plane" size="1 1 .05" material="grid" contype="0" conaffinity="0"/>
    <geom name="stand" type="box" size="0.012 0.012 0.03" pos="0 0 {HANG_Z + PALM_T*MM + 0.03:.4f}" rgba=".35 .35 .38 1" contype="0" conaffinity="0"/>

    <body name="palm" pos="0 0 {HANG_Z:.4f}" euler="{np.pi:.6f} 0 0">
      {cad["palm"] if cad else f'<geom name="palm" type="cylinder" size="{PALM_R*MM:.4f} {0.5*PALM_T*MM:.4f}" pos="0 0 {-0.5*PALM_T*MM:.4f}" rgba=".93 .93 .90 1" mass="0.12"/>'}
      <site name="palm_normal" pos="0 0 0" zaxis="0 0 1" size="0.003"/>
      {fingers}
      {cad["aux"] if cad else ""}
      {ring}
    </body>

    <body name="obj" pos="0 0 {oz:.4f}">
      <freejoint name="obj_free"/>
      {og}
      {mark}
    </body>
  </worldbody>

  {f'<tendon>{"".join(tend)}</tendon>' if tend else ""}

  <contact>
    {"".join(f'<exclude body1="palm" body2="{f}_prox"/>' for f in FINGERS)}
  </contact>

  {f'<equality>{"".join(eq)}</equality>' if eq else ""}

  <actuator>{"".join(act)}</actuator>

  <sensor>
    <framepos name="obj_pos" objtype="body" objname="obj"/>
    <frameangvel name="obj_angvel" objtype="body" objname="obj"/>
    {"".join(f'<touch name="touch_{f}" site="{f}_pad"/>' for f in FINGERS)}
    {"".join(f'<touch name="touch_{f}_prox" site="{f}_ppad"/>' for f in FINGERS)}
  </sensor>
</mujoco>'''


HAND_J = [f"{f}_{j}" for f in FINGERS for j in ("sw", "prox", "dist")]
IDX = {n: k for k, n in enumerate(HAND_J)}


def stiffness(cfg):
    """Diagonal joint stiffness over HAND_J (swivel spring depends on the config)."""
    ksw = swivel_spring(cfg)[0]
    return np.diag([ksw, K_PROX, K_DIST] * 3)


def actuation_matrix(m, cfg):
    """S (9 hand joints x motors): joint-velocity direction produced by each motor in free space.
    Swivel servo -> unit swivel motion (ring gear: all three swivels together).
    Flexion spool -> elastic-return response K^-1 R^T of the joints it pulls (Model O style
    underactuation); the orthogonal flexion mode is compliant, i.e. NOT actuated.
    A9: identity. A6d: K^-1 R^T of each of the two tendons. H3/C1: free-space K^-1 R^T with the
    swivel off its stop (extrahand_rank.py replaces these with contact-constrained columns).
    A4c: the ring column is phase-dependent (only engaged fingers) and is built in extrahand_rank.py."""
    c, kind = CONFIGS[cfg], kind_of(cfg)
    if kind == "direct": return np.eye(9), HAND_J
    if kind == "linkage":                       # each servo moves its finger along the four-bar (dq_dist/dq_prox = L3S_POLY[1] at 0)
        cols = []
        for f in FINGERS:
            s = np.zeros(9); s[IDX[f"{f}_prox"]] = 1; s[IDX[f"{f}_dist"]] = L3S_POLY[1]; cols.append(s / np.linalg.norm(s))
        return np.array(cols).T, HAND_J
    K = np.diag(stiffness(cfg)); cols = []
    def kr(f, sw_coef):
        r = np.zeros(9); r[IDX[f"{f}_sw"]] = sw_coef; r[IDX[f"{f}_prox"]] = 1; r[IDX[f"{f}_dist"]] = R_RATIO
        out = np.divide(r, K, out=np.zeros(9), where=K > 0); out[(K == 0) & (r != 0)] = 0
        return out
    if kind == "differential":
        for f in FINGERS:
            for sg in (1, -1): v = kr(f, sg * C_DIFF); cols.append(v / np.linalg.norm(v))
        return np.array(cols).T, HAND_J
    for grp in c["tendons"]:
        s = np.zeros(9)
        for f in grp: s += kr(f, -C_H if kind in ("helix", "cam") else 0.0)
        cols.append(s / np.linalg.norm(s))
    if kind == "cam":
        return np.sum(cols, 0, keepdims=True).T, HAND_J
    if c["swivel"] == "independent":
        for f in FINGERS:
            s = np.zeros(9); s[IDX[f"{f}_sw"]] = 1; cols.append(s)
    elif c["swivel"] == "ring":
        s = np.zeros(9)
        for f in FINGERS: s[IDX[f"{f}_sw"]] = 1
        cols.append(s / np.linalg.norm(s))
    return np.array(cols).T, HAND_J


def direct_targets(flex):
    """A9 proximal and distal joint targets (rad) equivalent to tendon command flex in [0, 1].
    flex = 0 opens the proximal joint to the spring rest, as a slack tendon does in A6."""
    return PROX_REST + (A9_PROX_CLOSED - PROX_REST) * flex, A9_DIST_GAIN * flex


def direct_action(prox, dist):
    """A9 normalised actions for proximal and distal joint targets in rad (inverse of Drive.apply)."""
    return 2 * (prox - PROX_LO) / (1.6 - PROX_LO) - 1, 2 * dist / 1.6 - 1


def cam_tension(phase, stance=0.7, t0=0.75, t1=1.0, tsw=0.45):
    """One finger's tendon command over a gait cycle (phase in rad). Stance: ramp t0 -> t1 (grip,
    then contact-triggered swivel stroke). Swing: drop to tsw (swivel springs back, grip eases),
    then back to t0."""
    x = (phase / (2 * np.pi)) % 1.0
    if x < stance: return t0 + (t1 - t0) * x / stance
    y = (x - stance) / (1 - stance)
    return t1 + (tsw - t1) * 2 * y if y < 0.5 else tsw + (t0 - tsw) * (2 * y - 1)


class Drive:
    """Maps a normalised policy action in [-1, 1]^n_action to MuJoCo ctrl, and applies the mechanism
    rules MJCF cannot express: A4c's tension-engaged clutches and C1's camshaft."""

    def __init__(self, cfg, m):
        self.cfg, self.m, self.kind = cfg, m, kind_of(cfg)
        self.nflex = 3 if self.kind == "linkage" else len(CONFIGS[cfg]["tendons"])
        self.n_action = 1 if self.kind == "cam" else m.nu
        if self.kind == "clutch":
            self.eq = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, f"clutch_{f}") for f in FINGERS]
            self.swq = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{f}_sw")] for f in FINGERS]
            self.ringq = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "ring")]
        self.phase = 0.0

    def grasp_action(self, flex=0.7, swivel=0.0):
        """Action that closes on the object with tendon command `flex` (or the equivalent) and the
        given swivel angle(s) in rad where a config can set them."""
        a = np.zeros(self.n_action, np.float32); k = self.kind; sw = np.broadcast_to(np.atleast_1d(swivel), (3,)) \
            if np.size(swivel) in (1, 3) else np.zeros(3)
        if k == "direct":
            for i in range(3):
                a[3*i] = sw[i] / SWIVEL_RANGE
                a[3*i+1:3*i+3] = direct_action(*direct_targets(flex))
        elif k == "differential":
            a[:] = 2 * (flex / 2) - 1
        elif k == "cam":
            a[0] = 0.0
        elif k == "linkage":
            a[:] = 2 * flex - 1
        else:
            a[:self.nflex] = 2 * flex - 1
            if self.m.nu > self.nflex and k == "tendon":
                a[self.nflex:] = (sw[:self.m.nu - self.nflex]) / SWIVEL_RANGE
        return a

    def reset(self, d, phase=0.0):
        self.phase = phase
        if self.kind == "clutch":
            self.ring_target = float(d.qpos[self.ringq]); self.tripped = [False] * 3
            for i in range(3): self._engage(d, i)

    def _engage(self, d, i):
        self.m.eq_data[self.eq[i], 0] = d.qpos[self.swq[i]] - d.qpos[self.ringq]   # sw = off + ring
        d.eq_active[self.eq[i]] = 1

    def apply(self, d, a, dt):
        a = np.clip(np.asarray(a, float), -1, 1); k = self.kind
        if k == "direct":
            for i in range(3):
                d.ctrl[3*i] = a[3*i] * SWIVEL_RANGE
                d.ctrl[3*i+1] = PROX_LO + 0.5 * (a[3*i+1] + 1) * (1.6 - PROX_LO)
                d.ctrl[3*i+2] = 0.5 * (a[3*i+2] + 1) * 1.6
        elif k in ("differential", "helix"):
            d.ctrl[:] = 0.5 * (a + 1)
        elif k == "linkage":                    # command in [0, 1] -> proximal angle target across the stroke
            d.ctrl[:] = L3S_OPEN + 0.5 * (a + 1) * (L3S_CLOSE - L3S_OPEN)
        elif k == "cam":
            self.phase += a[0] * CAM_RATE * dt
            d.ctrl[:] = [cam_tension(self.phase + 2 * np.pi * i / 3, **CAM_PROFILE) for i in range(3)]
        elif k == "clutch":
            d.ctrl[:3] = 0.5 * (a[:3] + 1); self.ring_target += a[3] * RING_SPEED * dt; d.ctrl[3] = self.ring_target
            for i in range(3):   # ratchet: tension engages; a trip at the end of the stroke releases;
                q = d.qpos[self.swq[i]]                 # re-latches only once the spring has returned it
                want = d.ctrl[i] > CLUTCH_T
                if not d.eq_active[self.eq[i]]:
                    if want and q > SW_RET_REF - CLUTCH_LATCH and not self.tripped[i]: self._engage(d, i)
                    if not want: self.tripped[i] = False
                elif not want or q < -SWIVEL_RANGE + CLUTCH_TRIP:
                    d.eq_active[self.eq[i]] = 0; self.tripped[i] = want
        else:
            d.ctrl[:self.nflex] = 0.5 * (a[:self.nflex] + 1)
            d.ctrl[self.nflex:] = a[self.nflex:] * SWIVEL_RANGE


def settle_grasp(cfg, flex=0.7, swivel=0.0, offset=(0, 0), hold=0.8, release=1.2, **kw):
    """Build, close on the object while it is pinned in place, then release it under gravity.
    Returns (model, data, drive)."""
    m = mujoco.MjModel.from_xml_string(build(cfg, **kw)); d = mujoco.MjData(m); dr = Drive(cfg, m)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "obj_free"); oq, ov = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
    d.qpos[oq:oq+2] += offset; q0 = d.qpos[oq:oq+7].copy()
    mujoco.mj_forward(m, d); dr.reset(d); a = dr.grasp_action(flex, swivel)
    for _ in range(int(hold / m.opt.timestep)):
        dr.apply(d, a, m.opt.timestep); mujoco.mj_step(m, d); d.qpos[oq:oq+7] = q0; d.qvel[ov:ov+6] = 0
    for _ in range(int(release / m.opt.timestep)):
        dr.apply(d, a, m.opt.timestep); mujoco.mj_step(m, d)
    return m, d, dr


if __name__ == "__main__":
    os.makedirs("models", exist_ok=True)
    for k, c in CONFIGS.items():
        path = f"models/extrahand_{k}.xml"
        open(path, "w").write(build(k))
        m = mujoco.MjModel.from_xml_path(path)
        hand = sum(m.body_mass[b] for b in range(1, m.nbody) if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) != "obj")
        print(f"wrote {path:24} motors={c['motors']} nu={m.nu} nq={m.nq} neq={m.neq}  hand mass {1000*hand:.0f} g")
