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

    def prism(self, comp, name, pts, z0, z1, op="new", body=None, axis="z"):
        z0, z1 = self.ev(z0), self.ev(z1)
        v = [(u, a, w) if axis == "y" else ((a, u, w) if axis == "x" else (u, w, a)) for u, w in pts for a in (z0, z1)]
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

CART = {name: cart for name, frame, fn, cart in geo.components()}

def build(params=None, angles=FINGER_ANG):
    p = params or values(); G = TrimeshBackend(p, angles)
    frames = {}
    for name, frame, fn, cart in geo.components():
        fn(G, name); frames[name] = frame
    return G, frames, p

def place(G, frames, p, pose=(0.0, 0.0, 0.0), per_finger=None, cartridge="A6", tools=False, hand=True):
    """World meshes [(instance, kind, part, mesh)] with the fingers at pose (swivel, prox, dist) in rad.
    cartridge: which actuation cartridge is fitted; tools: add the zero clips; hand: include palm, fingers, mount."""
    out = []
    for comp, items in G.tags.items():
        cart = CART[comp]
        if cart is None and not hand: continue
        if cart not in (None, cartridge) and not (tools and cart == "tool"): continue
        fr = frames[comp]
        if fr == "hand": insts = [(comp, np.eye(4), None)]
        elif fr.startswith("station:"):                      # placed at one finger only (per-finger geometry)
            k = int(fr.split(":")[1]); insts = [(comp, T_station(G.angles[k], p["BASE_R"]), k)]
        else: insts = [(geo.inst_name(comp, k), T_station(a, p["BASE_R"]), k) for k, a in enumerate(G.angles)]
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

def render(views, fn, title="extraHand v0.2 (offline preview of the Fusion feature list): palm, 3 fingers, A6 cartridge", ncols=None):
    import mujoco, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    COL = {"structure": ".88 .88 .86 1", "pad": ".16 .30 .70 1", "gear": ".80 .62 .25 1", "spool": ".85 .45 .15 1",
           "module": ".18 .18 .20 1", "tendon": ".95 .15 .15 1"}
    imgs = []
    for vi, (vt, parts, cam) in enumerate(views):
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
        R.update_scene(dd, c); imgs.append((vt, R.render())); R.close()
    nc = ncols or len(imgs); nr = (len(imgs) + nc - 1) // nc
    fig, axs = plt.subplots(nr, nc, figsize=(6 * nc, 6.4 * nr), dpi=100)
    for ax in np.atleast_1d(axs).ravel(): ax.axis("off")
    for ax, (t, im) in zip(np.atleast_1d(axs).ravel(), imgs): ax.imshow(im); ax.set_title(t, fontsize=12)
    plt.suptitle(title, fontsize=14)
    plt.tight_layout(rect=(0, 0, 1, 0.95)); plt.savefig(fn); plt.close(fig)

def comp_of(inst):
    if inst in CART: return inst
    b = inst.rstrip("0123456789"); return b[:-1] if b.endswith("_") else b

def clip_z(parts, z0, z1, r=60.0):
    """Parts cut to the slab z0..z1 (for the gear-layer views)."""
    box = trimesh.creation.box(extents=[2 * r, 2 * r, z1 - z0]); box.apply_translation([0, 0, (z0 + z1) / 2])
    out = []
    for inst, kind, part, m in parts:
        if m.bounds[1][2] < z0 or m.bounds[0][2] > z1: continue
        try: mm = trimesh.boolean.intersection([m, box], engine="manifold")
        except Exception: continue
        if len(mm.faces): out.append((inst, kind, part, mm))
    return out

def mass_of(parts):
    mass = {}
    for inst, kind, part, m in parts:
        g = SERVO_G if kind == "module" else abs(m.volume) / 1000 * DENS[kind]
        mass[kind] = mass.get(kind, 0) + g
    return mass

def interface_checks(G, frames, p, cart):
    """The shared interface, checked on the built geometry (not only by construction):
    lug sweep    the palm's clamp lugs, swept up the full cartridge height, hit nothing of the cartridge
                 (the palm can be lowered on and lifted off)
    engagement   a cartridge body sits at each sector's pitch point (pinion / ring / lock key)
    couplers     coupler centres (station axis, Z_CPL)"""
    parts = place(G, frames, p, cartridge=cart, hand=False)
    br, rl = p["BASE_R"], p["IF_R"]; rin = p["PALM_D"] / 2 - p["SHELL_T"]
    zl = p["Z_FLOOR"] + p["FLOOR_T"]
    hits = []
    for la in geo.lug_angles(G):
        pts = geo.to_hand(geo.rect(rl - 3 - br, rin + 0.5 - br, -p["LUG_W"] / 2, p["LUG_W"] / 2), la, br)
        sweep = trimesh.convex.convex_hull(np.array([(x, y, z) for x, y in pts for z in (zl + 0.05, p["Z_IF"])]))
        for inst, kind, part, m in parts:
            try: v = trimesh.boolean.intersection([sweep, m], engine="manifold").volume
            except Exception: v = 0.0
            if v > 0.5: hits.append(dict(lug=round(la), part=f"{inst}/{part}", mm3=round(v, 2)))
    zg = -(p["PLATE_T"] + 0.5 + p["GEAR_W"] / 2)
    engaged = []
    for a in G.angles:
        cube = trimesh.creation.box(extents=[0.4, 0.4, 0.4])
        cube.apply_translation([*geo.polar(br - p["GEAR_MOD"] * p["GEAR_Z"] / 2 - 0.5, a), zg])
        who = []
        for i, k, pt, m in parts:
            try: v = trimesh.boolean.intersection([cube, m], engine="manifold").volume
            except Exception: v = 0.0
            if v > 0.06: who.append(f"{i}/{pt}")
        engaged.append(who[0] if who else None)
    cpl = sorted([tuple(float(v) for v in np.round(m.bounds.mean(axis=0), 2)) for i, k, pt, m in parts if pt == "coupler"])
    return dict(lug_sweep_hits=hits, engagement=engaged, couplers=cpl)

if __name__ == "__main__":
    G, frames, p = build()
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".stl"): os.remove(os.path.join(OUT, f))
    r = math.radians
    # grasp posture = the sim's palm-down grasp of the 54 mm ball (prox ≈ 0.05, dist ≈ 0.7 rad)
    poses = {"home": (0, 0, 0), "rest on the stop (prox -17°)": (0, r(p["PROX_MIN"]), 0), "grasp": (0, 0.05, 0.7),
             "grasp, swivel +40": (r(40), 0.05, 0.7), "grasp, swivel -40": (r(-40), 0.05, 0.7), "curled 60/60": (0, r(60), r(60))}
    report = dict(cartridges={})
    for cart in geo.CARTRIDGES:
        home = place(G, frames, p, cartridge=cart)
        for inst, kind, part, m in home:
            cc = CART[comp_of(inst)]
            if cc == cart: m.export(os.path.join(OUT, f"{inst}__{kind}__{part}.stl"))
            elif cc is None and cart == "A6": m.export(os.path.join(OUT, f"{inst}__{kind}__{part}.stl"))
        wt = sum(m.is_watertight for *_, m in home)
        mass = mass_of(home); servos = sum(1 for x in home if x[1] == "module")
        R = dict(bodies=len(home), watertight=wt, servos=servos, mass_g={k: round(v, 1) for k, v in mass.items()},
                 total_g=round(sum(mass.values()), 1), poses={})
        print(f"\n== {cart}: {len(home)} bodies, watertight {wt}/{len(home)}, {servos} x XL330, "
              f"mass {sum(mass.values()):.0f} g (" + ", ".join(f"{k} {v:.0f}" for k, v in mass.items()) + ")")
        for name, q in poses.items():
            if cart in geo.LOCKED and q[0] != 0: continue                # keyed swivels cannot move
            hits = interference(place(G, frames, p, q, cartridge=cart))
            R["poses"][name] = hits
            fing = lambda s_: s_.split("/")[0].rstrip("0123456789") in ("prox", "dist")
            if hits and all(fing(h["a"]) and fing(h["b"]) for h in hits):
                print(f"   pose {name:26}: fingers touch each other only (expected with no object)"); continue
            print(f"   pose {name:26}: {'no interference' if not hits else str(len(hits)) + ' hits'}")
            for h in hits[:12]: print(f"      {h['a']:34} x {h['b']:34} {h['mm3']:8.2f} mm³")
        ic = interface_checks(G, frames, p, cart); R["interface"] = ic
        print(f"   lug sweep: {'clear' if not ic['lug_sweep_hits'] else ic['lug_sweep_hits']}")
        print(f"   swivel engagement at the 3 sector pitch points: {ic['engagement']}")
        print(f"   couplers (x, y, z): {[tuple(float(v) for v in c_) for c_ in ic['couplers']]}")
        report["cartridges"][cart] = R
    cp = {c: report["cartridges"][c]["interface"]["couplers"] for c in geo.CARTRIDGES}
    report["couplers_identical"] = all(cp[c] == cp["A6"] for c in cp)
    print("\ncoupler points identical across cartridges:", report["couplers_identical"])
    clip_hits = interference(place(G, frames, p, cartridge="A6", tools=True))
    clip_hits = [h for h in clip_hits if "zero_clip" in h["a"] + h["b"]]
    report["zero_clip_hits"] = clip_hits
    # hard stops: at the stop angle the tab just touches; 4° further open it must collide
    stops = {}
    for name, q, pair in (("prox stop", (0, r(p["PROX_MIN"]), 0), ("prox", "base")), ("prox stop - 4°", (0, r(p["PROX_MIN"] - 4), 0), ("prox", "base")),
                          ("dist stop", (0, 0.05, 0), ("dist", "prox")), ("dist stop - 4°", (0, 0.05, r(-4)), ("dist", "prox"))):
        hs = [h for h in interference(place(G, frames, p, q, cartridge="A6"), tol=0.05)
              if {h["a"].split("/")[0].rstrip("0123456789"), h["b"].split("/")[0].rstrip("0123456789")} == set(pair)]
        stops[name] = round(sum(h["mm3"] for h in hs), 2)
    report["stops_mm3"] = stops
    print("hard stops (overlap mm³; ~0 at the stop, > 0 past it):", stops)
    # sweep each joint over its full range: only the intended stop may touch
    sweep, palm_touch = [], []
    seg = lambda h_: h_.split("/")[0]
    for a in range(int(p["PROX_MIN"]), 93, 8):
        for d in range(0, 93, 15):
            hits = interference(place(G, frames, p, (0, r(a), r(d)), cartridge="A6"))
            own = [h for h in hits if seg(h["a"]).rstrip("0123456789") in ("base", "prox", "dist")
                   and seg(h["b"]).rstrip("0123456789") in ("base", "prox", "dist") and seg(h["a"])[-1] == seg(h["b"])[-1]]
            if own: sweep.append(dict(prox=a, dist=d, hits=own[:3]))
            if any("palm" in h["a"] + h["b"] for h in hits): palm_touch.append((a, d))
    report["fingertip_reaches_palm"] = palm_touch
    print("fingertip reaches the palm face at (prox, dist) deg:", palm_touch)
    report["finger_sweep"] = sweep
    print("finger self-collision sweep, prox -17..92 x dist 0..90 (anchors, tabs, links):", "clear" if not sweep else sweep[:4])
    print("zero clips on the palm (home pose):", "no interference" if not clip_hits else clip_hits)

    # key clearances (station frame numbers, mm)
    L = geo.drive_layout(G); xs = [q[0] for q in L["S"]]
    report["clearances_mm"] = dict(
        tendon_to_swivel_servo=round(-max(xs), 2),
        coupler_to_swivel_servo=round(-max(xs) - p["COUPLER_D"] / 2, 2),
        servo_corner_to_shell=round(p["PALM_D"] / 2 - p["SHELL_T"] - max(math.hypot(x + p["BASE_R"], y) for x, y in L["S"] + L["Pr"]), 2),
        a4_servo_corner_to_shell=round(p["PALM_D"] / 2 - p["SHELL_T"] - max(math.hypot(x, y) for x, y in geo.ring_layout(G)["body"]), 2),
        hand_height_below_palm=round(-p["Z_FLOOR"] + p["MOUNT_T"] + p["SPIGOT_H"], 1))
    print("clearances:", report["clearances_mm"])
    json.dump(report, open(os.path.join(OUT, "report.json"), "w"), indent=1)

    home = place(G, frames, p)
    curled = place(G, frames, p, per_finger=[(r(25), r(55), r(70)), (r(-15), r(70), r(80)), (r(5), r(40), r(60))])
    no_shell = [x for x in home if x[2] != "palm"]
    render([("home pose", home, ((0, 0, 0.01), 0.42, 135, -20)),
            ("fingers curled + swivelled", curled, ((0, 0, 0.03), 0.38, 60, -25)),
            ("inside the palm (shell hidden)", no_shell, ((0, 0, -0.035), 0.30, 135, -15)),
            ("palm face (12 stations, radial-3 layout)", home, ((0, 0, 0), 0.30, 90, -65))], os.path.join(HERE, "preview.png"))
    print("wrote preview.png")

    # the four cartridges: inside view (palm shell hidden) and the gear layer seen from below
    desc = {"A6": "A6: 6 x XL330 (3 swivel pinions, 3 spools)", "A4": "A4: 4 x XL330 (ring gear, 3 spools)",
            "A3": "A3: 3 x XL330 (3 spools, swivels keyed)", "A1": "A1: 1 x XL330 (whiffletree, swivels keyed)"}
    views = []
    for cart in geo.CARTRIDGES:
        parts = [x for x in place(G, frames, p, cartridge=cart) if x[2] != "palm"]
        views.append((desc[cart], parts, ((0, 0, -0.045), 0.32, 135, -12)))
    for cart in geo.CARTRIDGES:
        parts = place(G, frames, p, cartridge=cart)
        gl = clip_z([x for x in parts if x[2] not in ("mount",)], p["Z_IF"] + 0.05, -p["PLATE_T"] - 0.2)
        views.append((f"{cart}: gear layer from below", gl, ((0, 0, -0.01), 0.24, 90, 89)))
    render(views, os.path.join(HERE, "cartridges.png"), "extraHand actuation cartridges on one interface "
           "(top: palm shell hidden; bottom: sector gears and what engages them)", ncols=4)
    print("wrote cartridges.png")
