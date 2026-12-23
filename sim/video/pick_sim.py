"""V2 (3 motors) and V3 (4 motors) do the same job: can, cube and ball, from the left stands to the right stands.
Same finger model and grip settings as sim/v3 (torque capped at 0.4375 N m per motor, friction 0.6). The hand is carried by an ideal x-y-z stage, not an arm.
pick_sim.py          run both, write motion.json        pick_sim.py check    same job with shifted objects, other friction and weight"""
import os, sys, re, json, math, numpy as np, mujoco
from multiprocessing import Pool
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "v3"))
from hand4 import *
ANG['4'] = (90, 180, 270, 360)                                     # V3 is mounted turned by 45 deg, so its fingers meet the flat faces of the cube
STAND, XP, XQ = .030, -.085, .085                                  # stand height, pick x, place x
OBJS = [dict(n="can", g='type="cylinder" size=".025 .040"', h=.040, y=.110, m=.120, grip=.062), dict(n="cube", g='type="box" size=".020 .020 .020"', h=.020, y=0., m=.080, grip=.066), dict(n="ball", g='type="sphere" size=".027"', h=.027, y=-.110, m=.075, grip=.064)]
SEG = [("move", 1.1), ("lower", .8), ("close", .7), ("grip", .3), ("lift", .8), ("carry", 1.3), ("place", .9), ("open", .5), ("clear", .7)]
T1 = sum(s for _, s in SEG); UP = .235; START = 1.0; END = 1.6; TOTAL = START + 3 * T1 + END
sm = lambda x: (lambda v: v * v * v * (10 - 15 * v + 6 * v * v))(min(max(x, 0.), 1.))
def scene(kind, mu, mass, off):
    x = model(kind, mu=mu); i = x.index('<body name="obj"'); j = x.index("</worldbody>"); obj = ""
    for k, o in enumerate(OBJS):
        ox, oy = off[k]; obj += f'<body name="{o["n"]}" pos="{XP + ox:.5f} {o["y"] + oy:.5f} {STAND + o["h"] + .0002:.5f}"><freejoint name="{o["n"]}"/><geom name="{o["n"]}" {o["g"]} mass="{o["m"] * mass}" friction="{min(mu, .5)} .003 .0001" condim="4"/></body>'
        for sx in (XP, XQ):
            obj += f'<geom type="cylinder" size=".017 {STAND/2}" pos="{sx} {o["y"]} {STAND/2}" friction=".6 .003 .0001"/>'
            if o["n"] == "ball": obj += "".join(f'<geom type="capsule" size=".0015" fromto="{sx + .0155*math.cos(a):.5f} {o["y"] + .0155*math.sin(a):.5f} {STAND + .003} {sx + .0155*math.cos(a + math.pi/6):.5f} {o["y"] + .0155*math.sin(a + math.pi/6):.5f} {STAND + .003}"/>' for a in np.arange(12) * math.pi / 6)      # a raised ring the ball sits in
    obj += '<geom name="table" type="plane" size="1 1 .1" friction=".6 .003 .0001"/>'; x = x[:i] + obj + x[j:]
    x = re.sub(r'<body name="palm" pos="[^"]*" euler="([^"]*)">', r'<body name="palm" pos="0 0 0" euler="\1"><joint name="sx" type="slide" axis="1 0 0" damping="60"/><joint name="sy" type="slide" axis="0 -1 0" damping="60"/><joint name="sz" type="slide" axis="0 0 -1" damping="60"/>', x)
    return x.replace("</actuator>", "".join(f'<position name="{a}" joint="{a}" kp="9000" kv="160"/>' for a in ("sx", "sy", "sz")) + "</actuator>").replace('timestep=".002"', 'timestep=".001"')
def target(t):
    """-> hand x, y, palm height, close 0..1, object index, phase name, phase fraction"""
    if t < START: o = OBJS[0]; return XP, o["y"], UP, 0., 0, "ready", t / START
    k = min(int((t - START) / T1), 2); u = t - START - k * T1; o = OBJS[k]; low = STAND + o["h"] + o["grip"]
    if t >= START + 3 * T1: return XQ, OBJS[2]["y"], UP, 0., 2, "done", 1.
    for n, d in SEG:
        if u < d: break
        u -= d
    f = min(u / d, 1.); s = sm(f); prev = (XQ, OBJS[k - 1]["y"]) if k else (XP, o["y"])
    return {"move": (prev[0] + (XP - prev[0]) * s, prev[1] + (o["y"] - prev[1]) * s, UP, 0.), "lower": (XP, o["y"], UP + (low - UP) * s, 0.), "close": (XP, o["y"], low, s), "grip": (XP, o["y"], low, 1.), "lift": (XP, o["y"], low + (UP - low) * s, 1.),
            "carry": (XP + (XQ - XP) * s, o["y"], UP, 1.), "place": (XQ, o["y"], UP + (low + .0005 - UP) * s, 1.), "open": (XQ, o["y"], low + .0005, 1. - s), "clear": (XQ, o["y"], low + (UP - low) * s, 0.)}[n] + (k, n, f)
def run(a):
    kind, mu, mass, seed, rec = a; rng = np.random.default_rng(seed); off = rng.uniform(-.003, .003, (3, 2)) if seed else np.zeros((3, 2)); m = mujoco.MjModel.from_xml_string(scene(kind, mu, mass, off)); d = mujoco.MjData(m); n = len(ANG[kind]); t0 = math.radians(OPEN_DEG)
    jq = lambda s: int(m.joint(s).qposadr[0]); FP = [jq(f"f{i}_p") for i in range(n)]; FD = [jq(f"f{i}_d") for i in range(n)]; ids = {o["n"]: m.body(o["n"]).id for o in OBJS}; fr = []; peak = 0.; cf = np.zeros(6); table_hit = 0; warn = 0
    x, y, z, *_ = target(0); d.qpos[jq("sx")], d.qpos[jq("sy")], d.qpos[jq("sz")] = x, y, z
    for p, q in zip(FP, FD): d.qpos[p] = t0; d.qpos[q] = np.polyval(POLY[::-1], t0)
    lim = math.radians(68. if n == 3 else 54.); step = 1 / 30; tb = m.geom("table").id; lift = {}
    for i in range(int(TOTAL * 30)):
        for s in range(33 + (i % 3 == 0)):
            x, y, z, c, k, ph, f = target(d.time); d.ctrl[:n] = min(t0 + c * math.radians(CLOSE_DEG - OPEN_DEG), lim); d.ctrl[n:] = x, y, z; mujoco.mj_step(m, d); peak = max(peak, float(np.abs(d.actuator_force[:n]).max()))
        x, y, z, c, k, ph, f = target(d.time); F = np.zeros(n)
        for ci, con in enumerate(d.contact):
            b = [int(m.geom_bodyid[g]) for g in con.geom]; nm = [m.body(q).name for q in b]
            if ids[OBJS[k]["n"]] in b:
                w = [q for q in nm if q.startswith("f")]
                if w: mujoco.mj_contactForce(m, d, ci, cf); F[int(w[0][1])] += cf[0]
            if tb in list(con.geom) and any(q.startswith("f") for q in nm): table_hit += 1
        if ph == "carry" and .4 < f < .6: lift[k] = float(d.xpos[ids[OBJS[k]["n"]]][2])
        warn += int(d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
        if rec: fr.append(dict(t=round(d.time, 4), car=[float(d.qpos[jq(s)]) for s in ("sx", "sy", "sz")], deg=[math.degrees(d.qpos[p]) for p in FP], F=F.round(3).tolist(), tq=np.abs(d.actuator_force[:n]).round(4).tolist(), k=k, ph=ph, f=round(f, 3), obj={o["n"]: d.xpos[ids[o["n"]]].tolist() + d.xquat[ids[o["n"]]].tolist() for o in OBJS}))
    e = []; ok = []
    for kk, o in enumerate(OBJS): p = d.xpos[ids[o["n"]]]; dx = 1000 * float(np.hypot(p[0] - XQ, p[1] - o["y"])); up = abs(p[2] - STAND - o["h"]) < .004; e.append(round(dx, 1)); ok.append(bool(up and dx < 12 and lift.get(kk, 0) > .12))
    return dict(kind=kind, mu=mu, mass=mass, seed=seed, ok=ok, err_mm=e, peak=round(peak, 4), table_hit=table_hit, warn=warn, frames=fr)
if __name__ == "__main__":
    if "check" in sys.argv:
        J = [(k, mu, ms, s, 0) for k in "34" for mu, ms in ((.6, 1.), (.5, 1.), (.8, 1.), (.6, 1.5)) for s in (1, 2, 3, 4, 5)]
        with Pool(6) as p: R = p.map(run, J, chunksize=1)
        for k in "34":
            for mu, ms in ((.6, 1.), (.5, 1.), (.8, 1.), (.6, 1.5)): q = [r for r in R if (r["kind"], r["mu"], r["mass"]) == (k, mu, ms)]; print(f"{'V2' if k == '3' else 'V3'} friction {mu} weight x{ms}: placed", {o["n"]: f"{sum(r['ok'][i] for r in q)}/{len(q)}" for i, o in enumerate(OBJS)}, "worst mm", np.max([r["err_mm"] for r in q], 0))
    else:
        with Pool(2) as p: R = p.map(run, [(k, .6, 1., 0, 1) for k in "34"])
        for r in R: print({k: v for k, v in r.items() if k != "frames"}, len(r["frames"]))
        json.dump(dict(objs=[{k: v for k, v in o.items() if k != "g"} for o in OBJS], total=TOTAL, start=START, seg=SEG, hands={r["kind"]: r for r in R}), open(os.path.join(HERE, "motion.json"), "w"))
