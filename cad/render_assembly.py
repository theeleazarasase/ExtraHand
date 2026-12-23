"""
Finger assembly guide figure from the CAD feature list, with the hardware drawn in (M3 screws and nuts, the tendon,
the two O-rings).
  ../.venv/bin/python render_assembly.py   -> figures/finger_assembly.png
Coordinates are the station frame: z along the finger, +x dorsal (back of the finger), -x palmar (pad side), +y the
screw-head side, -y the nut side.
"""
import os, math
import numpy as np, trimesh
import preview as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figures", "finger_assembly.png")

def tube(pts, r):
    """Polyline as joined cylinders + ball joints."""
    parts = []
    for a, b in zip(pts[:-1], pts[1:]):
        a, b = np.array(a, float), np.array(b, float)
        if np.linalg.norm(b - a) < 1e-6: continue
        parts.append(trimesh.creation.cylinder(radius=r, segment=[a, b], sections=16))
    for p in pts:
        s = trimesh.creation.icosphere(subdivisions=1, radius=r); s.apply_translation(p); parts.append(s)
    return trimesh.util.concatenate(parts)

def screw(z, dy=0.0, L=16.0):
    """M3 socket-head screw along -y, head on the +y face (y = +7), at pin height z."""
    shank = trimesh.creation.cylinder(radius=1.5, segment=[[0, 7 + dy, z], [0, 7 - L + dy, z]], sections=24)
    head = trimesh.creation.cylinder(radius=2.75, segment=[[0, 7 + dy, z], [0, 10 + dy, z]], sections=24)
    return trimesh.util.concatenate([shank, head])

def nut(z, dy=0.0):
    """M3 nut in the -y pocket (2 mm deep, 0.4 proud)."""
    m = trimesh.creation.cylinder(radius=5.5 / math.sqrt(3), height=2.4, sections=6)
    m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    m.apply_translation([0, -7.4 + 1.2 + dy, z]); return m

def T(theta, z):  # flexion about the pin at height z (positive curls the tip toward -x)
    return pv.T_flex(theta, z)

if __name__ == "__main__":
    G, frames, p = pv.build()
    body = {comp: [(k, pt, b.mesh) for k, pt, b in G.tags[comp]] for comp in ("base", "prox", "dist")}
    z1, z2 = p["PIN_H"], p["PIN_H"] + p["L_PROX"]; zt = z2 + p["L_DIST"] - p["LINK_T"] / 2
    ap, ad = p["ARM_PROX"], p["ARM_DIST"]

    def finger(q1=0.0, q2=0.0, explode=0.0, pads=True, only=None):
        """Finger meshes at flexion q1, q2; explode spreads the links along z."""
        out = []
        for comp, items in body.items():
            if only and comp not in only: continue
            M = np.eye(4)
            if comp in ("prox", "dist"): M = T(q1, z1) @ M
            if comp == "dist": M = T(q1, z1) @ T(q2, z2)
            dz = {"base": 0, "prox": explode, "dist": 2 * explode}[comp]
            for kind, part, m in items:
                if part == "swivel_gear" or (kind == "pad" and not pads): continue
                mm = m.copy(); mm.apply_transform(M); mm.apply_translation([0, 0, dz]); out.append((comp, kind, part, mm))
        return out

    def tendon_pts(q1=0.0, q2=0.0, explode=0.0, tail=-25.0):
        """Tendon from the knot (dorsal side of the tip cross hole) down to below the base shaft."""
        def tf(M, pts, dz): return [tuple((M @ np.array([x, y, z, 1.0]))[:3] + [0, 0, dz]) for x, y, z in pts]
        Md = T(q1, z1) @ T(q2, z2); Mp = T(q1, z1)
        dist = tf(Md, [(p["LINK_T"] / 2 + 1.2, 0, zt - 6), (-ad, 0, zt - 6), (-ad, 0, z2 - 5.4)], 2 * explode)
        prox = tf(Mp, [(-ap, 0, z2 - 8), (-ap, 0, z1 - 7)], explode)
        base = [(0, 0, z1 - 6.4), (0, 0, tail)]
        return dist + prox + base

    def bands(q1=0.0, q2=0.0):
        """The two O-rings as loops around their bars (inner strand x 8, outer strand x 11.5)."""
        Mp = T(q1, z1); Md = T(q1, z1) @ T(q2, z2)
        def P_(M, x, z): return tuple((M @ np.array([x, 0, z, 1.0]))[:3])
        I = np.eye(4)
        prox_loop = [P_(I, 8, 6.2), P_(I, 11.5, 6.2), P_(Mp, 11.5, 24.3), P_(Mp, 8, 24.3), P_(I, 8, 6.2)]
        dist_loop = [P_(Mp, 8, 43.7), P_(Mp, 11.5, 43.7), P_(Md, 11.5, 68.3), P_(Md, 8, 68.3), P_(Mp, 8, 43.7)]
        return [("band_p", "spool", "o-ring 1.0 x 10", tube(prox_loop, 0.5)),
                ("band_d", "spool", "o-ring 2.5 x 12.5", tube(dist_loop, 1.25))]

    r = math.radians; views = []
    # 1  parts and hardware
    lay = []
    for comp, dx in (("base", -30), ("prox", 0), ("dist", 30)):
        for c_, k, pt, m in finger(only=[comp]):
            mm = m.copy(); mm.apply_translation([0, dx, 0]); lay.append((c_, k, pt, mm))
    hw = []
    for k_, z in enumerate((-12, -18)):
        s = screw(0); s.apply_translation([0, -60 - 7, z + 25 - 0]); hw.append(("hw", "module", "screw", s))
        n = nut(0); n.apply_translation([0, -48, z + 25]); hw.append(("hw", "module", "nut", n))
    views.append(("1  per finger: base, prox, dist, 2 pads, 2 x M3 x 16, 2 x M3 nut,\n2 O-rings, about 300 mm of 0.5 mm PE line",
                  lay + hw, ((0, -0.012, 0.045), 0.36, 180, -8)))
    # 2  tendon threaded through the separate parts (exploded)
    ex = 22.0
    views.append(("2  thread the line first: knot at the tip hole, down the\ndist channel, prox channel, out through the base shaft",
                  finger(explode=ex, pads=False) + [("t", "tendon", "line", tube(tendon_pts(explode=ex), 0.45))],
                  ((0, 0, 0.06), 0.42, 90, 0)))
    # 3  distal joint: screw from the round-hole side, nut in the hex pocket
    j3 = finger(pads=False, only=["prox", "dist"]) + [("s", "module", "screw", screw(z2, dy=14)), ("n", "module", "nut", nut(z2, dy=-10))]
    views.append(("3  distal joint: nut into the hex pocket (-y side),\nscrew in from the round-hole side (+y)",
                  j3 + [("t", "tendon", "line", tube(tendon_pts()[:5], 0.45))], ((0, 0, 0.052), 0.20, 135, -20)))
    # 4  proximal joint
    j4 = finger(pads=False) + [("s", "module", "screw", screw(z1, dy=14)), ("n", "module", "nut", nut(z1, dy=-10)),
                               ("s2", "module", "screw", screw(z2)), ("n2", "module", "nut", nut(z2))]
    views.append(("4  proximal joint the same way; snug, then back off\n1/4 turn so each joint swings freely",
                  j4 + [("t", "tendon", "line", tube(tendon_pts(), 0.45))], ((0, 0, 0.012), 0.20, 135, -20)))
    # 5  O-rings on the dorsal bars, finger resting on its stops
    q_rest = (r(p["PROX_MIN"]), 0.0)
    asm = lambda q: (finger(*q) + bands(*q) + [("s", "module", "screw", (lambda m: (m.apply_transform(np.eye(4)), m)[1])(screw(z1))),
                                                ("n", "module", "nut", nut(z1))]
                     + [(nm, "module", nm, (lambda m: (m.apply_transform(T(q[0], z1)), m)[1])(f(z2)))
                        for nm, f in (("s2", screw), ("n2", nut))] + [("t", "tendon", "line", tube(tendon_pts(*q), 0.45))])
    views.append(("5  O-rings over the dorsal bars: 1.0 x 10 on the proximal\njoint, 2.5 x 12.5 on the distal; the finger rests on its stops",
                  asm(q_rest), ((0, 0, 0.045), 0.40, -90, 0)))
    # 6  pull test
    views.append(("6  test: pull the line below the base; the proximal joint\ncloses first, then the distal; let go and it springs back",
                  asm((r(55), r(45))), ((0, 0, 0.04), 0.40, -90, 0)))
    pv.render(views, OUT, "extraHand finger assembly (one finger; build three)", ncols=3)
    print("wrote", OUT)
