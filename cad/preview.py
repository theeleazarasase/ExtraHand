"""
Offline build of the extraHand geometry (no Fusion needed): the same feature list as the Fusion script
(fusion/ExtraHandFusion/extrahand_geometry.py), built with trimesh + manifold from the hand_params.py seed.

  ../.venv/bin/python preview.py
    -> out/preview/<comp>[<station>]__<kind>__<part>.stl   (hand frame, home pose)
    -> preview.png                                          (renders: home pose, curled + swivelled, palm face)
    -> out/preview/report.json + console:                   interference at 5 finger poses, clearances, mass

It checks the geometry before anyone opens Fusion. The Fusion build remains the master (its params.json and STLs
supersede this once you run it).
"""
import os, sys, json, math, re, itertools
import numpy as np, trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "fusion", "ExtraHandFusion"))
import extrahand_geometry as geo
from hand_params import values, FINGER_ANG

OUT = os.path.join(HERE, "out", "preview")
DENS = {"structure": 1.27 * 0.55, "pad": 1.10, "gear": 1.27, "spool": 1.27, "tendon": 0.97}   # g/cm³ (PETG at ~55 % fill)
SERVO_G = 18.0                                                                               # XL330-M288-T, g


class Body:
    def __init__(self, name, mesh): self.name, self.mesh = name, mesh


class TrimeshBackend:
    def __init__(self, params, angles):
        self.v, self.angles, self.tags = params, angles, {}

    def P(self, name): return self.v[name]

    def ev(self, x):
        if not isinstance(x, str): return float(x)
        return float(eval(re.sub(r"\b(mm|deg)\b", "", x), {"__builtins__": {}}, self.v))

    def _apply(self, op, mesh, body, name):
        if op == "new": return Body(name, mesh)
        f = trimesh.boolean.union if op == "join" else trimesh.boolean.difference
        body.mesh = f([body.mesh, mesh], engine="manifold"); return body

    def cyl(self, comp, name, axis, c, d, a0, ln, op="new", body=None):
        d, a0, ln = self.ev(d), self.ev(a0), self.ev(ln)
        if op == "cut" and d < 0.1: return body
        m = trimesh.creation.cylinder(radius=d / 2, height=ln, sections=72)
        m.apply_translation([0, 0, a0 + ln / 2])                        # local (u, v, w), w axial
        M = {"z": [[1, 0, 0, c[0]], [0, 1, 0, c[1]], [0, 0, 1, 0]],     # cyclic permutations keep the winding
             "x": [[0, 0, 1, 0], [1, 0, 0, c[0]], [0, 1, 0, c[1]]],
             "y": [[0, 1, 0, c[0]], [0, 0, 1, 0], [1, 0, 0, c[1]]]}[axis]
        m.apply_transform(np.vstack([M, [0, 0, 0, 1]]))
        return self._apply(op, m, body, name)

    def prism(self, comp, name, pts, z0, z1, op="new", body=None):
        z0, z1 = self.ev(z0), self.ev(z1)
        v = [(x, y, z) for x, y in pts for z in (z0, z1)]
        return self._apply(op, trimesh.convex.convex_hull(np.array(v)), body, name)

    def join(self, comp, target, tools, name):
        target.mesh = trimesh.boolean.union([target.mesh] + [t.mesh for t in tools], engine="manifold"); return target

    def tag(self, comp, kind, part, body):
        self.tags.setdefault(comp, []).append((kind, part, body)); return body


def T_station(ang, base_r, swivel=0.0):
    a = math.radians(ang)
    R = trimesh.transformations.rotation_matrix(a, [0, 0, 1])
    return R @ trimesh.transformations.translation_matrix([base_r, 0, 0]) @ trimesh.transformations.rotation_matrix(swivel, [0, 0, 1])

def T_flex(theta, z):    # positive flexion curls the tip toward -x (MuJoCo axis 0 -1 0)
    return trimesh.transformations.rotation_matrix(-theta, [0, 1, 0], point=[0, 0, z])

def build(params=None, angles=FINGER_ANG):
    p = params or values(); G = TrimeshBackend(p, angles)
    frames = {}
    for name, frame, fn in geo.components():
        fn(G, name); frames[name] = frame
    return G, frames, p

def place(G, frames, p, pose=(0.0, 0.0, 0.0), per_finger=None):
    """World meshes [(instance, kind, part, mesh)] with the fingers at pose (swivel, prox, dist) in rad."""
    out = []
    for comp, items in G.tags.items():
        insts = [(comp, np.eye(4), None)] if frames[comp] == "hand" else \
                [(f"{comp}{k}", T_station(a, p["BASE_R"]), k) for k, a in enumerate(G.angles)]
        for inst, T, k in insts:
            sw, q1, q2 = (per_finger[k] if (per_finger and k is not None) else pose)
            for kind, part, b in items:
                m = b.mesh.copy()
                if comp in ("base", "prox", "dist"):
                    J = np.eye(4)
                    if comp in ("prox", "dist"): J = T_flex(q1, p["PIN_H"]) @ J
                    if comp == "dist": J = T_flex(q1, p["PIN_H"]) @ T_flex(q2, p["PIN_H"] + p["L_PROX"])
                    m.apply_transform(T_station(G.angles[k], p["BASE_R"], sw) @ J)
                else:
                    m.apply_transform(T)
                out.append((inst, kind, part, m))
    return out

def interference(parts, tol=0.5):
    hits = []
    for (i1, k1, p1, m1), (i2, k2, p2, m2) in itertools.combinations(parts, 2):
        if i1 == i2: continue                                          # parts of one instance (e.g. gear on its shaft)
        b1, b2 = m1.bounds, m2.bounds
        if np.any(b1[1] < b2[0]) or np.any(b2[1] < b1[0]): continue
        try: v = trimesh.boolean.intersection([m1, m2], engine="manifold").volume
        except Exception: v = 0.0
        if v > tol:
            hits.append(dict(a=f"{i1}/{p1}", b=f"{i2}/{p2}", mm3=round(v, 2)))
    return hits

def render(views, fn):
    import mujoco, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    COL = {"structure": ".88 .88 .86 1", "pad": ".16 .30 .70 1", "gear": ".80 .62 .25 1", "spool": ".85 .45 .15 1",
           "module": ".18 .18 .20 1", "tendon": ".95 .15 .15 1"}
    imgs = []
    for vi, (title, parts, cam) in enumerate(views):
        d = os.path.join(OUT, "render", f"v{vi}"); os.makedirs(d, exist_ok=True)      # own folder: MuJoCo caches meshes by path
        for f in os.listdir(d): os.remove(os.path.join(d, f))
        assets, geoms = [], []
        for n, (inst, kind, part, m) in enumerate(parts):
            fn_ = f"m{n}.stl"; mm = m.copy(); mm.apply_scale(0.001); mm.export(os.path.join(d, fn_))
            assets.append(f'<mesh name="m{n}" file="{fn_}"/>'); geoms.append(f'<geom type="mesh" mesh="m{n}" rgba="{COL[kind]}"/>')
        xml = f'''<mujoco><compiler meshdir="{d}"/><visual><global offwidth="900" offheight="900" fovy="15"/><quality shadowsize="4096"/></visual>
          <asset><texture name="sky" type="skybox" builtin="gradient" rgb1=".97 .97 .98" rgb2=".80 .83 .88" width="64" height="64"/>{"".join(assets)}</asset>
          <worldbody><light pos=".3 -.3 .6" dir="-.5 .5 -1" diffuse=".8 .8 .8" castshadow="false"/><light pos="-.3 .2 -.4" dir=".5 -.3 1" diffuse=".45 .45 .45" castshadow="false"/>
          {"".join(geoms)}</worldbody></mujoco>'''
        m = mujoco.MjModel.from_xml_string(xml); dd = mujoco.MjData(m); mujoco.mj_forward(m, dd)
        R = mujoco.Renderer(m, 900, 900); c = mujoco.MjvCamera()
        c.lookat[:], c.distance, c.azimuth, c.elevation = cam; c.distance *= 3.0   # narrow fov: near-orthographic
        R.update_scene(dd, c); imgs.append((title, R.render())); R.close()
    fig, axs = plt.subplots(1, len(imgs), figsize=(6 * len(imgs), 6.4), dpi=100)
    for ax, (t, im) in zip(np.atleast_1d(axs), imgs): ax.imshow(im); ax.set_title(t, fontsize=12); ax.axis("off")
    plt.suptitle("extraHand v0.1 (offline preview of the Fusion feature list): palm, 3 fingers, A6 cartridge", fontsize=14)
    plt.tight_layout(rect=(0, 0, 1, 0.95)); plt.savefig(fn); plt.close(fig)

if __name__ == "__main__":
    G, frames, p = build()
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".stl"): os.remove(os.path.join(OUT, f))
    home = place(G, frames, p)
    for inst, kind, part, m in home: m.export(os.path.join(OUT, f"{inst}__{kind}__{part}.stl"))
    print(f"built {len(home)} bodies; watertight: {sum(m.is_watertight for *_, m in home)}/{len(home)}")

    # mass
    mass = {}
    for inst, kind, part, m in home:
        g = SERVO_G if kind == "module" else abs(m.volume) / 1000 * DENS[kind]
        mass[kind] = mass.get(kind, 0) + g
    print("mass estimate (g): " + ", ".join(f"{k} {v:.0f}" for k, v in mass.items()) + f"  | total {sum(mass.values()):.0f} g (target ≤ 350)")

    # interference at several finger poses (rad): home, open rest, curled, swivelled both ways
    r = math.radians
    # grasp posture = the sim's palm-down grasp of the 54 mm ball (prox ≈ 0.05, dist ≈ 0.7 rad)
    poses = {"home": (0, 0, 0), "open rest (prox -23°)": (0, r(-23), 0), "grasp": (0, 0.05, 0.7),
             "grasp, swivel +40": (r(40), 0.05, 0.7), "grasp, swivel -40": (r(-40), 0.05, 0.7), "curled 60/60": (0, r(60), r(60))}
    report = dict(mass_g={k: round(v, 1) for k, v in mass.items()}, total_g=round(sum(mass.values()), 1), poses={})
    for name, q in poses.items():
        hits = interference(place(G, frames, p, q))
        report["poses"][name] = hits
        print(f"pose {name:26}: {'no interference' if not hits else str(len(hits)) + ' hits'}")
        for h in hits[:12]: print(f"    {h['a']:34} x {h['b']:34} {h['mm3']:8.2f} mm³")

    # key clearances (station frame numbers, mm)
    L = geo.drive_layout(G); xs = [q[0] for q in L["S"]]
    report["clearances_mm"] = dict(
        tendon_to_swivel_servo=round(-max(xs), 2),
        servo_corner_to_shell=round(p["PALM_D"] / 2 - p["SHELL_T"] - max(math.hypot(x + p["BASE_R"], y) for x, y in L["S"] + L["Pr"]), 2),
        hand_height_below_palm=round(-p["Z_FLOOR"] + p["MOUNT_T"] + p["SPIGOT_H"], 1))
    print("clearances:", report["clearances_mm"])
    json.dump(report, open(os.path.join(OUT, "report.json"), "w"), indent=1)

    curled = place(G, frames, p, per_finger=[(r(25), r(55), r(70)), (r(-15), r(70), r(80)), (r(5), r(40), r(60))])
    no_shell = [x for x in home if x[2] != "palm"]
    render([("home pose", home, ((0, 0, 0.01), 0.42, 135, -20)),
            ("fingers curled + swivelled", curled, ((0, 0, 0.03), 0.38, 60, -25)),
            ("inside the palm (shell hidden)", no_shell, ((0, 0, -0.035), 0.30, 135, -15)),
            ("palm face (12 stations, radial-3 layout)", home, ((0, 0, 0), 0.30, 90, -65))], os.path.join(HERE, "preview.png"))
    print("wrote preview.png")
