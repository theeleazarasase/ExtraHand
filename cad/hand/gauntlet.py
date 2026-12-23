"""extraHand gauntlet: CONCEPT. The bow shows the force.
A motor on the back of the hand turns the root of a printed bow that arches over the finger. The bow's far end is a pin in an open slot on the fingertip cradle:
  the slot is parallel to the fingertip, so the pin can only push square to it; and the slot is open at the front, so the finger can always slide out, powered or not.
The bow is two flexible strips with a stiff silver needle between them. No force: needle flush. Force: the strips bend and the needle stands proud, so wearer and trainer see the force.
Run: gauntlet.py forces | gauntlet.py render"""
import sys, os, math, json, itertools, numpy as np, trimesh
import cadquery as cq, manifold3d as mf
from scipy.optimize import differential_evolution
TAU = dict(M077=215., M288=520.)                       # XL330 stall torque at 5 V, N mm
NOFF, E, WS = 12.5, 2000., 4.0                         # slot height above the finger axis; PETG N/mm2; width of each bow strip
FING = dict(index=dict(seg=(44., 25., 19.), rel=(1., 1.1, .6), box=((-30, -6), (26, 34), (70, 125))), middle=dict(seg=(48., 29., 20.), rel=(1., 1.1, .6), box=((-34, -6), (26, 34), (70, 135))), thumb=dict(seg=(36., 24.), rel=(1., .9), box=((-16, -6), (26, 34), (50, 105))))
G = np.arange(0, 86, 5.)
def fk(f, tot):
    seg, rel = np.array(f["seg"]), np.array(f["rel"]); a = np.cumsum(rel * math.radians(tot) / rel.sum()); d = np.stack([np.cos(a), -np.sin(a)], 1); return np.vstack([[0, 0], np.cumsum(seg[:, None] * d, 0)]), a
def tip(f, tot, A, L):                                 # where the bow's pin sits: s along the slot, lever arm of the motor, pin position
    J, a = fk(f, tot); t = np.array([math.cos(a[-1]), -math.sin(a[-1])]); n = np.array([math.sin(a[-1]), math.cos(a[-1])]); o = J[-2] + NOFF * n; v = o - A; b = v @ t; D = b * b - v @ v + L * L
    if D < 0: return None
    s = -b + math.sqrt(D); R = o + s * t; return s, float((R - A) @ t), R, t, n, J, a
def rise(f, A, L):
    need = 0
    for g in G:
        s_, _, R, *_, J, a = tip(f, g, A, L); u = (R - A) / np.linalg.norm(R - A); n = np.array([-u[1], u[0]])
        for P, rad in [(J[0], 11.)] + [(J[i], 10. - i) for i in range(1, len(J) - 1)]:
            q = P - A; s = q @ u / L
            if .06 < s < .97: need = max(need, (q @ n + rad + 5.5) / (4 * s * (1 - s)))
    return need
def cost(p, f):
    A = p[:2]; r = [tip(f, g, A, p[2]) for g in G]
    if any(x is None for x in r): return 1e3
    s = np.array([x[0] for x in r]); arm = min(x[1] for x in r); return np.ptp(s) + 2 * max(0, rise(f, A, p[2]) - 21) + 3 * max(0, 30 - arm) + 3 * max(0, 6 - s.min()) + 3 * max(0, s.max() - 20)
def design():
    fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gauntlet_design.json"); D = {}
    for k, f in FING.items(): b = differential_evolution(cost, f["box"], args=(f,), seed=1, maxiter=50, popsize=10); D[k] = dict(A=b.x[:2].tolist(), L=float(b.x[2]), rise=float(rise(f, b.x[:2], b.x[2])))
    json.dump(D, open(fn, "w"), indent=1); return D
N = 60; TH = lambda x: 4.6 - 1.7 * x                   # bow thickness, root to tip
def bow(D, R, F=0., t=None, n=None):
    """Center line of the bow from motor to pin, unloaded and with force F at the pin."""
    A = np.array(D["A"]); u = (R - A) / np.linalg.norm(R - A); m = np.array([-u[1], u[0]]); x = np.linspace(0, 1, N + 1); P = A + np.outer(x * D["L"], u) + np.outer(4 * D["rise"] * x * (1 - x), m)
    mid = (P[1:] + P[:-1]) / 2; ds = np.linalg.norm(np.diff(P, axis=0), axis=1); xm = (x[1:] + x[:-1]) / 2; I = 2 * WS * TH(xm) ** 3 / 12; f = -F * np.array(n) if n is not None else np.zeros(2)
    r = P[-1] - mid; M = r[:, 0] * f[1] - r[:, 1] * f[0]; k = M * ds / (E * I); act = xm > .10; k = k * act; Q = P.copy()
    for j in range(N + 1): d = P[j] - mid[:j]; Q[j] = P[j] + np.array([-(k[:j] * d[:, 1]).sum(), (k[:j] * d[:, 0]).sum()])
    return P, Q, float(np.abs(6 * M / (2 * WS * TH(xm) ** 2)).max())
def forces(D):
    out = {}
    for k, f in FING.items():
        r = []
        for g in G:
            s, arm, R, t, n, *_ = tip(f, g, np.array(D[k]["A"]), D[k]["L"]); P, Q, sg = bow(D[k], R, 2.0, t, n); r.append([g, round(s, 1), round(TAU["M077"] / arm, 2), round(TAU["M288"] / arm, 2), round(float(np.linalg.norm(Q[-1] - P[-1])), 1), round(sg, 1)])
        out[k] = r
    return out
# ───────── shapes ─────────
def cqm(w):
    v, f = w.val().tessellate(.04, .12); m = trimesh.Trimesh([(p.x, p.y, p.z) for p in v], f); m.merge_vertices(); return m
def ribbon(P, th, y0, y1):
    d = np.gradient(P, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]; n = np.stack([-d[:, 1], d[:, 0]], 1); h = th[:, None] / 2; up, lo = P + n * h, P - n * h
    return cq.Workplane("XZ", origin=(0, y0, 0)).moveTo(*up[0]).spline([tuple(q) for q in up[1:]], includeCurrent=True).lineTo(*lo[-1]).spline([tuple(q) for q in lo[::-1][1:]], includeCurrent=True).close().extrude(-(y1 - y0))
def cyl(c, r, y0, y1): return cq.Workplane("XZ", origin=(0, y0, 0)).center(float(c[0]), float(c[1])).circle(r).extrude(-(y1 - y0))
def belt(a, ra, b, rb, y0, y1): from build import arcs; return arcs([((float(b[0]), float(b[1])), rb), ((float(a[0]), float(a[1])), ra)], "XZ", (0, y0, 0)).extrude(-(y1 - y0))
def module(k, D, tot, F, side, num):
    """One finger's drive in its own plane (x forward, z up from the knuckle). side = +1 or -1: which way the motor sits."""
    f, d = FING[k], D[k]; A = np.array(d["A"]); s, arm, R, t, n, J, a = tip(f, tot, A, d["L"]); P, Q, _ = bow(d, R, F, t, n)
    # the finger holds the pin still, so the motor turns further by the amount the bow gives
    dv = Q[-1] - A; pv = R - A; g = math.atan2(pv[1], pv[0]) - math.atan2(dv[1], dv[0]); rot = lambda X: A + (X - A) @ np.array([[math.cos(g), math.sin(g)], [-math.sin(g), math.cos(g)]]); Q, P = rot(Q), rot(P)
    x = np.linspace(0, 1, N + 1); th = TH(x); o = {}; i0, i1 = 5, N - 7; e = lambda w: w.edges("|Y").fillet(.0) if False else w
    b = ribbon(Q[i0:], th[i0:], 2.0, 2.0 + WS).union(ribbon(Q[i0:], th[i0:], -2.0 - WS, -2.0)).union(ribbon(Q[:i0 + 5], th[:i0 + 5] + 1.2, -6, 6)).union(ribbon(Q[N - 11:N - 5], th[N - 11:N - 5] + .9, -6, 6)).union(ribbon(Q[i1:], th[i1:] + .6, -2.6, 2.6)).union(cyl(A, 9.5, -6, 6)).union(cyl(R, 3.3, -2.6, 2.6))
    b = b.cut(ribbon(Q[N - 5:], th[N - 5:] + 8, 2.6, 9)).cut(ribbon(Q[N - 5:], th[N - 5:] + 8, -9, -2.6)); o["bow"] = cqm(b)
    j = N - 11; o["needle"] = cqm(ribbon(P[2:j], np.linspace(4.4, 1.8, N + 1)[2:j] + .5, -1.35, 1.35)); o["pin"] = cqm(cyl(R, 1.5, -6.2, 6.2))
    # motor pod: same shape family as the hand's pods
    from build import facet
    y0, y1 = (6.6, 37.) if side > 0 else (-37., -6.6); PO = [tuple(A + q) for q in ((-5, 13), (6.5, 13), (13.5, 6), (13.5, -6), (6.5, -13), (-30, -13), (-36, -7), (-36, 3), (-29, 10))]
    pod = facet(PO, -37., -31.5, 4.6, -6.6); fy = -37.
    for q in range(4): x = A[0] - 12.5 - 5.2 * q; top = A[1] + 13 - (0 if x > A[0] - 5 else (A[0] - 5 - x) / 24. * 3); pod = pod.union(cq.Workplane("XZ", origin=(0, -30.5, 0)).polyline([(x - 2.2, top - 1), (x - .1, top + 1.0), (x + .8, top + 1.0), (x + .8, top - 1)]).close().extrude(-20)).cut(cq.Workplane("XZ", origin=(0, -29.0, 0)).polyline([(x + .8, top + 3), (x + 2.8, top + 3), (x + 1.2, top - 5), (x - .8, top - 5)]).close().extrude(-17))
    for q in range(4): x = A[0] - 15. - 3.6 * q; pod = pod.union(cq.Workplane("XY", origin=(0, 0, A[1] - 7.6)).polyline([(x - 1.3, -36.9), (x - .45, -38.), (x + .45, -38.), (x + 1.3, -36.9)]).close().extrude(12.8))
    hx = lambda af, a, b: cq.Workplane("XZ", origin=(float(A[0]), a, float(A[1]))).polygon(6, af / math.cos(math.pi / 6)).extrude(-(b - a))
    pod = pod.cut(hx(15.6, -39, -35.8)); cap = hx(15.2, -37.7, -35.8).faces("<Y").edges().chamfer(.5); sl = cq.Workplane("XZ", origin=(float(A[0]), -37.2, float(A[1]))).slot2D(7.2, 1.6, 30).extrude(1.0); cap = cap.cut(sl)
    for q in range(num): w = math.radians(125 + (q - (num - 1) / 2) * 28); cap = cap.cut(cyl(A + 4.7 * np.array([math.cos(w), math.sin(w)]), .75, -38.5, -37.2))
    if side > 0: pod, cap = pod.mirror("XZ"), cap.mirror("XZ")
    o["pod"] = cqm(pod)
    o["badge"] = cqm(cap); o["hubcap"] = cqm(cyl(A, 6.2, -7.2, -6.0) if side > 0 else cyl(A, 6.2, 6.0, 7.2))
    # fingertip cradle, drawn along +x with the finger axis at z = 0, then moved onto the last bone
    rf = 9.0 if k != "thumb" else 10.; ro = rf + 2.2; c = cq.Workplane("YZ", origin=(1, 0, 0)).circle(ro).circle(rf).extrude(23)
    c = c.cut(cq.Workplane("XY").box(60, 30, 11).translate((10, -15 * side, -1.5)))                                # open on the side away from the motor: the finger can leave sideways
    c = c.edges("|X").fillet(.9)
    fin = cq.Workplane("XZ", origin=(0, -6.4, 0)).polyline([(1, 7), (1, 11), (4.5, 15.6), (22, 15.6), (27, 13.2), (27, 10.2), (24, 7)]).close().extrude(-12.8)
    slot = cq.Workplane("XZ", origin=(0, 10, 0)).center(18.5, NOFF).slot2D(29, 3.3).extrude(20)
    c = c.union(fin.cut(cq.Workplane("YZ").circle(rf).extrude(60))).cut(slot).cut(cq.Workplane("XY").box(60, 6.2, 12).translate((18, 0, ro + 5.6)))
    M = trimesh.transformations.rotation_matrix(a[-1], (0, 1, 0)); M[:3, 3] = (J[-2][0], 0, J[-2][1]); m = cqm(c); m.apply_transform(M); o["cradle"] = m
    p = cq.Workplane("YZ", origin=(3, 0, 0)).circle(rf + .05).circle(rf - 1.5).extrude(19).intersect(cq.Workplane("XY").box(60, 15, 8).translate((10, 0, -rf + .6)))
    for q in range(8): p = p.cut(cq.Workplane("YZ", origin=(5 + 2 * q, 0, 0)).circle(rf - .9).circle(rf - 1.7).extrude(.9))
    m = cqm(p); m.apply_transform(M); o["pad"] = m
    return o, J, a
Rm = trimesh.transformations.euler_matrix
def frames():
    T = dict(index=Rm(0, 0, math.radians(3), "sxyz"), middle=Rm(0, 0, math.radians(-1.5), "sxyz"), thumb=Rm(math.radians(-50), math.radians(6), math.radians(44), "sxyz")); T["index"][:3, 3] = (0, 12.5, 0); T["middle"][:3, 3] = (4, -12.5, 1.5); T["thumb"][:3, 3] = (-44, 58, -25); return T
TS = int(os.environ.get("TS", -1))
SIDE = dict(index=(1, 1), middle=(-1, 2), thumb=(TS, 3))
def drives(D, cs, Fs):
    o, S = {}, {}
    for k, M in frames().items():
        m, J, a = module(k, D, cs[k], Fs[k], *SIDE[k])
        for n, q in m.items(): q.apply_transform(M); o[f"{n}_{k}"] = q
        S[k] = trimesh.transform_points(np.c_[J[:, 0], np.zeros(len(J)), J[:, 1]], M)
    return o, S
def arm_skin(S):                                       # mannequin hand: smooth union of tapered capsules, meshed once
    import vtk; from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy
    C = []
    for k, r in (("index", (10, 9, 8.2, 7.2)), ("middle", (10.3, 9.3, 8.4, 7.4)), ("thumb", (11.5, 10.2, 8.6))): C += [(S[k][i], S[k][i + 1], r[i], r[i + 1]) for i in range(len(S[k]) - 1)]
    for y, x, L, dz in ((-34, -1, (42, 26, 19), 0), (-53, -10, (33, 19, 17), -3)):
        p = np.array([x, y, dz], float); th = 0
        for i, l in enumerate(L): th += math.radians((26, 34, 20)[i]); q = p + l * np.array([math.cos(th), -.05, -math.sin(th)]); C.append((p, q, 9.4 - i * .8 - (y < -50), 8.6 - i * .8 - (y < -50))); p = q
    for y0, x0, z0, r in ((12.5, 0, -1, 11.5), (-12.5, 4, 0, 11.5), (-34, -1, -1, 11), (-53, -10, -4, 10)): C.append((np.array([x0, y0, z0]), np.array([-88, -8 + (y0 + 12) * .34, -5]), r, 15))
    C += [(np.array([-88, 8, -8]), S["thumb"][0], 15, 12.5), (np.array([-60, 14, -12]), S["thumb"][0], 13, 10), (np.array([-88, 2, -5]), np.array([-175, -4, -5]), 19, 24), (np.array([-88, -14, -5]), np.array([-175, -14, -5]), 18, 23)]
    h = 1.6; lo, hi = np.array([-150, -72, -88]), np.array([112, 92, 30]); n = ((hi - lo) / h).astype(int) + 1; X = np.stack(np.meshgrid(*[lo[i] + h * np.arange(n[i]) for i in range(3)], indexing="ij"), -1).astype(np.float32); acc = np.zeros(n, np.float32); kk = .42
    for p, q, r0, r1 in C: v = np.float32(q - p); w = np.clip(((X - np.float32(p)) @ v) / (v @ v), 0, 1); acc += np.exp(-kk * (np.linalg.norm(X - np.float32(p) - w[..., None] * v, axis=-1) - (r0 + (r1 - r0) * w)))
    sd = -np.log(acc + 1e-30) / kk; sd[[0, -1]] = sd[:, [0, -1]] = sd[:, :, [0, -1]] = 9.; im = vtk.vtkImageData(); im.SetDimensions(*n); im.SetSpacing(h, h, h); im.SetOrigin(*lo); im.GetPointData().SetScalars(numpy_to_vtk(sd.ravel(order="F"), deep=True)); 
    def iso(v): fe = vtk.vtkFlyingEdges3D(); fe.SetInputData(im); fe.SetValue(0, .6 + v); fe.Update(); pd = fe.GetOutput(); return trimesh.Trimesh(vtk_to_numpy(pd.GetPoints().GetData()), vtk_to_numpy(pd.GetPolys().GetConnectivityArray()).reshape(-1, 3)[:, ::-1], process=True)
    return iso
man = lambda m: mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
def tri(M): g = M.to_mesh(); return trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts, process=True)
def prism(pts, z0, z1): return cqm(cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0))
def plates(iso):
    Fm = frames(); top = man(iso(3.6)) - man(iso(.4)); soft_ = man(iso(2.0)) - man(iso(.3)); o = {}
    K = [(-132, -20), (-132, 10), (-122, 16), (-98, 13), (-80, 14), (-66, 30), (-52, 42), (-26, 42), (-14, 32), (-10, 16), (-20, 0), (-10, -16), (-14, -40), (-26, -48), (-50, -48), (-64, -36), (-80, -22), (-98, -21), (-122, -26)]
    k = top ^ man(prism(K, 0, 60))
    for i in range(4): w = 8. - i; x = -76 - 6.5 * i; k = k - man(prism([(x - 1, -4 - w), (x + 1, -4 - w + 1.2), (x + 1, -4 + w), (x - 1, -4 + w - 1.2)], 0, 60))
    o["keel"] = tri(k); m = prism([(-52, -12), (-46, -16), (-14, -16), (-8, -10), (-8, 10), (-14, 16), (-46, 16), (-52, 12)], 0, 40); m.apply_transform(Fm["thumb"]); o["saddle"] = tri(top ^ man(m))
    band = lambda x0, x1: prism([(x0, -99), (x1, -99), (x1, 99), (x0, 99)], -90, 40)
    o["strap_wrist"] = tri((soft_ ^ man(band(-124, -100))) - man(prism(K, 0, 60))); o["strap_palm"] = tri((soft_ ^ man(band(-46, -28))) - man(prism(K, 0, 60)) - man(m)); return o
def build(cs=dict(index=52, middle=58, thumb=34), Fs=dict(index=2.0, middle=.0, thumb=1.0)):
    D = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gauntlet_design.json"))); o, S = drives(D, cs, Fs); iso = arm_skin(S); o["skin"] = iso(0.); o.update(plates(iso))
    h = cq.Workplane("XY").box(38, 34, 15).edges("|Z").chamfer(9).faces(">Z").edges().chamfer(4.5).translate((-112, -5, 22)); o["hub"] = cqm(h); o["ring_hub"] = cqm(cq.Workplane("XY", origin=(-112, -5, 29.2)).polygon(6, 18).polygon(6, 15.4).extrude(.9))
    return o
def clear(D):                                          # smallest gap between drives over 4 curls each; motor housings as convex hulls, plus the wrist hub
    Fm = frames(); H = lambda m: man(m.convex_hull); X = {}
    for k in FING:
        for g in (0, 30, 60, 85):
            q = {n: m.apply_transform(Fm[k]) for n, m in module(k, D, g, 0., *SIDE[k])[0].items() if n in ("bow", "pod", "cradle", "badge", "hubcap")}
            if g == 0: X[k] = [H(q["pod"] + q["badge"]), H(q["hubcap"])]
            X[k] += [man(q["bow"]), H(q["cradle"])]
    X["hub"] = [man(trimesh.creation.box((38, 34, 15)).apply_translation((-112, -5, 22)))]
    return {f"{a}-{b}": round(min(p.min_gap(q, 20.) for p in X[a] for q in X[b]), 2) for a, b in itertools.combinations(X, 2)}
if __name__ == "__main__":
    if "forces" in sys.argv:
        D = design() if "design" in sys.argv else json.load(open("gauntlet_design.json")); f = forces(D); json.dump(dict(design=D, rows=f), open("gauntlet_forces.json", "w"), indent=1)
        for k in f: print(k, {a: np.round(b, 1).tolist() for a, b in D[k].items()}); print("  curl, slot mm, N at stall M077, M288, bow give mm at 2 N, stress MPa"); [print("  ", r) for r in f[k][::4] + f[k][-1:]]
        print("gap between drives, mm", clear(D))
    if "render" in sys.argv:
        import render as V; P = build(); C = {}
        for n in P: C[n] = "#d9d4cd" if n == "skin" else V.METAL if n.split("_")[0] in ("needle", "badge", "pin", "ring", "hubcap") else V.RUBBER if n[:3] in ("pad", "str") else V.SHELL
        V.SUF = ""; V.render("gauntlet", P, (250, 390, 300), (-28, 6, -6), size=(1700, 1300), ang=26, colors=C)
        V.render("gauntlet_side", P, (60, 560, 90), (-20, 0, -8), size=(1700, 1100), ang=22, colors=C)
