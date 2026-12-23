"""
Linkage finger (variant L): kinematics, interference over the full stroke, renders and print files.
  ../.venv/bin/python linkfinger.py
    -> console: distal angle and slider position over the stroke, interference at every step
    -> figures/linkfinger.png           (straight, half curled, fully curled; exploded parts)
    -> out/print/linkfinger/*.stl + extrahand_linkfinger.3mf   (one finger, print orientation)
The geometry is extrahand_linkfinger.py (built by Fusion as the hidden "fingerL" components).
"""
import os, sys, math, itertools
import numpy as np, trimesh
import preview as pv
from export_print import write_3mf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "fusion", "ExtraHandFusion"))
import extrahand_linkfinger as lf

OUT = os.path.join(HERE, "out", "print", "linkfinger")

def rigid_2pt(a0, b0, a1, b1):
    """4x4 transform (rotation about y + translation in x, z) mapping points a0 -> a1 and the direction a0b0 -> a1b1."""
    t0 = math.atan2(b0[1] - a0[1], b0[0] - a0[0]); t1 = math.atan2(b1[1] - a1[1], b1[0] - a1[0]); d = t1 - t0
    # rotation in the (x, z) plane by d (counter-clockwise when x is right and z is up) = rotation about y by -d
    R = trimesh.transformations.rotation_matrix(-d, [0, 1, 0], point=[a0[0], 0, a0[1]])
    R[0, 3] += a1[0] - a0[0]; R[2, 3] += a1[1] - a0[1]
    return R

def pose(G, th):
    """Meshes [(name, kind, part, mesh)] of the variant at proximal angle th (rad)."""
    k0, k = lf.kin(0.0), lf.kin(th)
    H, LP = lf.LF["H"], lf.LF["LP"]
    T = {"base_L": np.eye(4), "prox_L": pv.T_flex(th, H),
         "dist_L": pv.T_flex(th, H) @ pv.T_flex(k["q2"], H + LP),
         "coupler_L": rigid_2pt(k0["B0"], k0["D"], k["B0"], k["D"]),
         "drivelink_L": rigid_2pt(k0["S"], k0["K"], k["S"], k["K"]),
         "slider_L": trimesh.transformations.translation_matrix([0, 0, k["S"][1] - k0["S"][1]])}
    out = []
    for comp, M in T.items():
        for kind, part, b in G.tags[comp]:
            m = b.mesh.copy(); m.apply_transform(M); out.append((comp, kind, part, m))
    return out

def check(G, degs):
    rows = []
    for d in degs:
        parts = [x for x in pose(G, math.radians(d)) if x[2] != "swivel_gear"]
        hits = []
        for (c1, k1, p1, m1), (c2, k2, p2, m2) in itertools.combinations(parts, 2):
            if c1 == c2: continue
            if np.any(m1.bounds[1] < m2.bounds[0]) or np.any(m2.bounds[1] < m1.bounds[0]): continue
            try: v = trimesh.boolean.intersection([m1, m2], engine="manifold").volume
            except Exception: v = 0.0
            if v > 0.05: hits.append((p1, p2, round(v, 2)))
        k = lf.kin(math.radians(d))
        rows.append((d, math.degrees(k["q2"]), k["S"][1] - lf.LF["H"], hits))
    return rows

if __name__ == "__main__":
    p = pv.values(); G = pv.TrimeshBackend(p, pv.FINGER_ANG)
    for name, fn in lf.COMPONENTS: fn(G, name)
    print(f"linkage finger: {sum(len(v) for v in G.tags.values())} bodies, watertight "
          f"{sum(b.mesh.is_watertight for v in G.tags.values() for _, _, b in v)}")
    rows = check(G, list(range(-10, 91, 10)))
    print(" prox   dist   slider(rel pin)   interference")
    for d, q2, s, hits in rows:
        print(f"{d:5.0f}  {q2:5.1f}  {s:8.2f}         {'none' if not hits else hits}")
    # renders
    def view(th, title, cam): return (title, pose(G, math.radians(th)), cam)
    H = lf.LF["H"]
    pv.render([view(0, "straight (rod up)", ((0, 0, 0.055), 0.40, -90, 0)),
               view(45, "half curled", ((0, 0, 0.05), 0.40, -90, 0)),
               view(90, "fully curled (rod pulled 7.1 mm)", ((0, 0, 0.045), 0.40, -90, 0)),
               view(45, "half curled, from the nut side", ((0, 0, 0.05), 0.40, 140, -15))],
              os.path.join(HERE, "figures", "linkfinger.png"), "Linkage finger (variant L): coupled four-bar, push-rod drive", ncols=4)
    print("wrote figures/linkfinger.png")
    # print files: one finger
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT): os.remove(os.path.join(OUT, f))
    DORSAL_DOWN = trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])
    FLAT = trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])          # y -> z: links lie flat
    PALMAR_DOWN = trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0])
    # The slider and drive link print together, dorsal side down. Install the steel rod afterward.
    home = {part: m for c_, kind, part, m in pose(G, 0.0)}
    parts = {"base_L": home["base_L"], "prox_L": home["prox_L"], "dist_L": home["dist_L"], "coupler_L": home["coupler_L"],
             "driver_L": trimesh.util.concatenate([home["slider_L"], home["drivelink_L"]]),
             "prox_pad_L": home["prox_pad_L"], "dist_pad_L": home["dist_pad_L"]}
    orient = {"base_L": np.eye(4), "prox_L": DORSAL_DOWN, "dist_L": DORSAL_DOWN, "coupler_L": FLAT,
              "driver_L": DORSAL_DOWN, "prox_pad_L": DORSAL_DOWN, "dist_pad_L": DORSAL_DOWN}
    placed, x = [], 0.0
    rigid = [pt for pt in orient if not pt.endswith("pad_L")]
    for part, m0 in parts.items():
        if True:
            m = m0.copy(); m.apply_transform(orient[part])
            m.apply_translation([-m.bounds.mean(axis=0)[0], -m.bounds.mean(axis=0)[1], -m.bounds[0][2]])
            m.export(os.path.join(OUT, f"{part}.stl"))
            e = m.extents; print(f"  {part:12} {e[0]:5.1f} x {e[1]:5.1f} x {e[2]:5.1f} mm  bodies {len(m.split(only_watertight=False))}")
            if part in rigid: placed.append((part, m.copy()))
    # two rows so one finger fits a 180 mm bed: long links on top, the small parts below
    meshes = dict(placed); placed = []
    zrot = trimesh.transformations.rotation_matrix(math.pi / 2, [0, 0, 1])
    if meshes["coupler_L"].extents[1] > meshes["coupler_L"].extents[0]: meshes["coupler_L"].apply_transform(zrot)
    for row, names in ((0.0, ["prox_L", "dist_L"]), (-26.0, ["coupler_L", "base_L"]), (-50.0, ["driver_L"])):
        x = 0.0
        for nm in names:
            m = meshes[nm]; m.apply_translation([x - m.bounds[0][0], row - m.bounds.mean(axis=0)[1], 0]); placed.append((nm, m))
            x += m.extents[0] + 8
    allb = np.vstack([m.bounds for _, m in placed]); c = (allb.min(axis=0) + allb.max(axis=0)) / 2
    for _, m in placed: m.apply_translation([90 - c[0], 90 - c[1], 0])
    write_3mf(os.path.join(OUT, "extrahand_linkfinger.3mf"), placed)
    allb = np.vstack([m.bounds for _, m in placed])
    print(f"wrote {OUT}/extrahand_linkfinger.3mf: {len(placed)} objects, footprint "
          f"{np.ptp(allb[:, 0]):.0f} x {np.ptp(allb[:, 1]):.0f} mm")


# ─────────────────────────────── L3 cartridge with three linkage fingers ───────────────────────────────
def l3_scene(G, p, th, palm=True):
    """Palm, mount, L3 cage and drives, and three linkage fingers at proximal angle th (rad)."""
    import extrahand_cartridge_L3 as l3
    out = []
    for comp in (("palm", "mount") if palm else ()) + ("cage_L3",):
        for kind, part, b in G.tags[comp]: out.append((comp, kind, part, b.mesh.copy()))
    dS = lf.kin(th)["S"][1] - lf.kin(0.0)["S"][1]
    dphi = l3.phi_of(dS) - math.radians(l3.L3["PHI0"])
    for k, a in enumerate(G.angles):
        Ts = pv.T_station(a, p["BASE_R"]); zk = l3.L3["LEVELS"][k]
        for c_, kind, part, m in pose(G, th):
            m.apply_transform(Ts); out.append((f"{c_}{k}", kind, part, m))
        for kind, part, b in G.tags[f"drive_L3_{k}"]:
            m = b.mesh.copy()
            if part == "crank_L3": m.apply_transform(trimesh.transformations.rotation_matrix(dphi, [1, 0, 0], point=[0, 0, zk]))
            if part == "pusher_L3": m.apply_translation([0, 0, dS])
            m.apply_transform(Ts); out.append((f"drive_L3_{k}/{part}", kind, part, m))
    return out

def check_L3(G, p, degs):
    rows = []
    for d in degs:
        parts = [x for x in l3_scene(G, p, math.radians(d)) if x[2] != "swivel_gear" or True]
        hits = []
        for (i1, k1, p1, m1), (i2, k2, p2, m2) in itertools.combinations(parts, 2):
            if i1 == i2: continue
            if np.any(m1.bounds[1] < m2.bounds[0]) or np.any(m2.bounds[1] < m1.bounds[0]): continue
            try: v = trimesh.boolean.intersection([m1, m2], engine="manifold").volume
            except Exception: v = 0.0
            if v > 0.05: hits.append((i1, i2, round(v, 2)))
        rows.append((d, hits))
    return rows

if __name__ == "__main__" and "--L3" in sys.argv or __name__ == "__main__":
    import extrahand_cartridge_L3 as l3
    G3, frames3, p3 = pv.build()
    print("\nL3 cartridge with three linkage fingers:")
    for d, hits in check_L3(G3, p3, [-10, 0, 30, 60, 90]):
        dS = lf.kin(math.radians(d))["S"][1] - lf.kin(0.0)["S"][1]
        print(f"  prox {d:4d}  crank {math.degrees(l3.phi_of(dS)):6.1f} deg  pusher {dS:6.2f} mm  "
              f"{'no interference' if not hits else hits[:6]}")
    ic = pv.interface_checks(G3, frames3, p3, "L3")
    print("  lug sweep:", "clear" if not ic["lug_sweep_hits"] else ic["lug_sweep_hits"])
    print("  swivel engagement:", ic["engagement"])
    mass = pv.mass_of([x for x in l3_scene(G3, p3, 0.0)])
    print("  hand mass with L3 and linkage fingers (g):", round(sum(mass.values())), {k: round(v) for k, v in mass.items()})
    # renders: palm shell hidden, straight and at the empty-hand touch point; one drive close up
    no_palm = lambda th: [x for x in l3_scene(G3, p3, math.radians(th)) if x[0] != "palm"]
    drive0 = lambda th: [x for x in l3_scene(G3, p3, math.radians(th), palm=False)
                         if x[0].startswith("drive_L3_0") or x[0] in ("base_L0", "slider_L0")]
    pv.render([("L3 + linkage fingers, straight", no_palm(0), ((0, 0, -0.01), 0.42, 135, -15)),
               ("closing (proximal 12 deg)", no_palm(12), ((0, 0, -0.01), 0.42, 135, -15)),
               ("finger 0 drive: servo, crank, pusher, clamp", drive0(0), ((0.0, 0.035, -0.035), 0.22, 200, -10))],
              os.path.join(HERE, "figures", "cartridge_L3.png"), "L3 push-pull cartridge for the linkage fingers", ncols=3)
    print("  wrote figures/cartridge_L3.png")
    # print files: cage, 3 pushers, 3 crank discs (as built: cage floor down, pushers yoke down, discs on edge)
    O3 = os.path.join(HERE, "out", "print", "L3"); os.makedirs(O3, exist_ok=True)
    for f in os.listdir(O3): os.remove(os.path.join(O3, f))
    plate, xo = [], 0.0
    items = [("cage_L3", next(b.mesh for kd, pt, b in G3.tags["cage_L3"] if pt == "cage"))]
    for k in range(3):
        for kd, pt, b in G3.tags[f"drive_L3_{k}"]:
            if pt in ("pusher_L3", "crank_L3"): items.append((f"{pt}_{k}", b.mesh))
    for nm, m0 in items:
        m = m0.copy(); m.apply_translation([-m.bounds.mean(axis=0)[0], -m.bounds.mean(axis=0)[1], -m.bounds[0][2]])
        m.export(os.path.join(O3, f"{nm}.stl"))
        e = m.extents; print(f"  {nm:12} {e[0]:5.1f} x {e[1]:5.1f} x {e[2]:5.1f} mm  watertight {m.is_watertight}")
        if nm != "cage_L3":
            mm = m.copy(); mm.apply_translation([xo - mm.bounds[0][0], 0, 0]); plate.append((nm, mm)); xo += e[0] + 6
    allb = np.vstack([m.bounds for _, m in plate]); c = (allb.min(axis=0) + allb.max(axis=0)) / 2
    for _, m in plate: m.apply_translation([90 - c[0], 90 - c[1], 0])
    write_3mf(os.path.join(O3, "extrahand_L3_moving_parts.3mf"), plate)
    cg = trimesh.load(os.path.join(O3, "cage_L3.stl")); cg.apply_translation([90, 90, 0])
    write_3mf(os.path.join(O3, "extrahand_L3_cage.3mf"), [("cage_L3", cg)])
    print(f"  wrote {O3}: extrahand_L3_cage.3mf, extrahand_L3_moving_parts.3mf")
