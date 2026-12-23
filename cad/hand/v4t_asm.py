"""Poses and checks for V4T.  v4t_asm.py frame | swing | carts | pull | podoff | unit | wires"""
import sys, itertools
from check import *
import assembly as _a
P4 = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts4t"); DX = 5.5; ANG = {1: 90.0, 2: 180.0, 3: 270.0, 4: 0.0}      # bus ID -> slot angle: 1 and 3 fixed, 2 and 4 moving
MOVE = ("palm_a", "base_a", "keeper", "horn5", "palm_pad"); FIX = ("palm_b", "floor_b", "shell", "plate5", "tail", "badge5"); ZHORN, ZPL, PHI, HOLE = -79.0, -81.8, 90.0, (29.5, 43.5)
_m = {}
def part(n):
    if n not in _m: _m[n] = trimesh.load(os.path.join(P4, n + ".stl"), process=True)
    return _m[n].copy()
def seat4(k, s=0.): return Rz(ANG[k] + (s if k in (2, 4) else 0)) @ T(DX)
RX = trimesh.transformations.rotation_matrix
def m5_mat(): return Rz(PHI) @ T(0, 0, ZHORN - HORN_FACE) @ np.array([[0, 0, -1, ZS], [-1, 0, 0, XS], [0, 1, 0, 0], [0, 0, 0, 1.]])      # servo: finger frame -> motor 5
def ring3(ro, ri, z0, z1): m = trimesh.creation.annulus(ri, ro, z1 - z0, sections=64); m.apply_translation((0, 0, (z0 + z1) / 2)); return m
def zc(x, y, r, z0, z1): m = trimesh.creation.cylinder(r, z1 - z0, sections=32); m.apply_translation((x, y, (z0 + z1) / 2)); return m
def frame(s=0.):
    o = {}
    for n in MOVE[:-1]: o[n] = part(n).apply_transform(Rz(s))
    o["palm_pad"] = mesh("palm_pad").apply_translation((0, 0, 3.8)).apply_transform(Rz(s))
    for n in FIX[:-1]: o[n] = part(n)
    b = part("badge5"); b.apply_transform(Rz(PHI) @ T(-38.4, 0, -99.0) @ Rz(-90)); o["badge5"] = b
    o["servo5"] = mesh("servo").apply_transform(m5_mat())
    o["brg_top"] = ring3(9, 6, -4.2, -.2); o["brg_low"] = ring3(21, 15, -76.2, -69.2)
    o["bolt_m4"] = trimesh.util.concatenate([zc(0, 0, 3.5, -4.2, -.2), zc(0, 0, 1.98, -74.2, -4.2)]).apply_transform(Rz(s))
    o["nut_m4"] = trimesh.creation.cylinder(7.0 / math.sqrt(3), 3.2, sections=6).apply_translation((0, 0, -72.0)).apply_transform(Rz(s))
    for i, (x, y) in enumerate([(sx * 29.0, sy * 19.0) for sx in (-1, 1) for sy in (-1, 1)]): o[f"m3_unit:{i}"] = trimesh.util.concatenate([zc(x, y, 2.75, -91.6, -88.6), zc(x, y, 1.48, -88.6, -68.6)]).apply_transform(Rz(PHI))
    for i, (a, x, y) in enumerate([(a, x, -1.2) for a in (90, 270) for x in (24.8, 32.4)]): o[f"m3_floor:{i}"] = trimesh.util.concatenate([zc(x, y, 2.75, -60.5, -57.5), zc(x, y, 1.48, -74.5, -60.5)]).apply_transform(Rz(a))
    return o
def carts(s=0., deg=0, pods=True, only=(1, 2, 3, 4)):
    o = {}; D = deg if isinstance(deg, dict) else {k: deg for k in only}
    for k in only:
        for n, m in finger(D[k], k).items():
            if pods or n not in ("pod", "badge"): o[f"{n}:{k}"] = m.apply_transform(seat4(k, s))
    return o
# wiring: controller -> 5 -> 1 -> 2 -> 3 -> 4. The groove ring is fixed; cables to 2 and 4 flex in the pockets under those cartridges
def dropv(k, side, s):
    x = 12.6 if side == 0 else 21.4; xe = 8.5 if side == 0 else 13.5; M = seat4(k, s)
    return [tuple((M @ np.array([*p, 1.]))[:3]) for p in [(x, -38.2, -40.0), (x, -44.2, -40.0), (x, -44.2, -54.3), (x, -37.0, -55.4), (xe + 1, -26.0, -55.3), (xe, -21.5, -58.4)]]
def wires4(s=0., ctrl=True):
    pol3 = lambda a, r, z: (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z); ang = lambda p: math.degrees(math.atan2(p[1], p[0])); up = lambda a, ref: a + 360 * math.ceil((ref - a) / 360); out = {}
    for i, (j, k) in enumerate(((1, 2), (2, 3), (3, 4))):
        A, B = dropv(j, 0 if j == 1 else 1, s), dropv(k, 0, s); a0 = ang(A[-1]); a1 = up(ang(B[-1]), a0); n = max(2, int(abs(a1 - a0 - 8) / 9)); out[f"cable{i + 1}"] = tube(A + [pol3(a, 15.0, -58.6) for a in np.linspace(a0 + 4, a1 - 4, n + 1)] + B[::-1])
    M = Rz(PHI); q = lambda *p: tuple((M @ np.array([*p, 1.]))[:3]); H = pol3(HOLE[1], HOLE[0], 0); zc_ = -117.1; B = dropv(1, 1, 0)[:4]
    out["cable5"] = tube([q(21.2, -4.4, zc_ + .3), q(21.2, -4.4, zc_ - 5.5), q(21.0, -17.4, zc_ - 5.5), q(21.0, -21.6, -104.0), (H[0], H[1], -84.0), (H[0], H[1], -57.0)] + B[::-1])
    if ctrl: out["cable0"] = tube([q(21.2, 4.4, zc_ + .3), q(21.2, 4.4, zc_ - 5.5), q(19.0, 12.0, zc_ - 5.6), q(19.0, 24, -122.8), q(19.0, 70, -122.8)])
    return out
def length(m): return float(np.linalg.norm(np.diff(smooth_path_len(m), axis=0), axis=1).sum())
OKAY = {frozenset(p): v for p, v in ((("bolt_m4", "nut_m4"), 60), (("m3_unit", "x"), 0))}
def lim(a, b):
    n = {a.split(":")[0], b.split(":")[0]}
    if n == {"bolt_m4", "nut_m4"}: return 60.
    if "horn5" in n and "servo5" in n: return 1.
    if "badge5" in n: return .8
    if "palm_pad" in n and "bolt_m4" in n: return 40.
    return .05
def rigid(n): return n.split(":")[0] in MOVE + ("bolt_m4", "nut_m4") or n.split(":")[-1] in ("2", "4") and ":" in n and not n.startswith("m3")
if __name__ == "__main__":
    mode = sys.argv[1]; import check
    def hit(t, a, b, v, l=None):
        if v > (lim(a, b) if l is None else l): check.bad += 1; print(f"  HIT {t}: {a} x {b} {v:.2f} mm3")
    if mode == "frame":                                                        # frame against itself, at rest and at both stops
        for s in (0, -5, 5):
            F = frame(s)
            for a, b in itertools.combinations(F, 2):
                if s == 0 or rigid(a) != rigid(b): hit(f"swing {s}", a, b, vol(F[a], F[b]))
        for s in (-6.4, 6.4):
            F = frame(s); print("stop contact at", s, "deg:", {(a, b): round(vol(F[a], F[b]), 1) for a, b in itertools.combinations(F, 2) if rigid(a) != rigid(b) and vol(F[a], F[b]) > .05})
    if mode == "carts":                                                        # every cartridge against the frame, all curls and swings
        for s in (-6.0, 0, 6.0):
            F = frame(s)
            for d in (-20, 10, 40, 54):
                C = carts(s, d, only=(1, 2))
                for n, m in C.items():
                    for b in F: hit(f"swing {s} curl {d}", n, b, vol(m, F[b]))
    if mode == "swing":                                                        # moving cartridge against both neighbors
        for s in (-6.0, 6.0):
            A = {d: carts(s, d, only=(2,)) for d in (-20, 10, 32, 54)}; B = {d: carts(0, d, only=(1, 3)) for d in (-20, 10, 32, 54)}
            for d in A:
                for e in B:
                    for n in A[d]:
                        for b in B[e]:
                            if {n.split(":")[0], b.split(":")[0]} & {"pod", "badge", "carrier", "servo", "link", "horn_screw"}: hit(f"swing {s}, {d}/{e} deg", n, b, vol(A[d][n], B[e][b]))
    if mode in ("pull", "podoff"):                                             # each housing, then each cartridge, slides straight out with everything else in place
        for k in (1, 2):
            F = {**frame(0), **carts(0, 0, only=[j for j in (1, 2, 3, 4) if j != k])}; C = carts(0, 0, only=(k,)); mv = {n: m for n, m in C.items() if (n.split(":")[0] in ("pod", "badge")) == (mode == "podoff")}; u = np.array([math.cos(math.radians(ANG[k])), math.sin(math.radians(ANG[k])), 0])
            if mode == "podoff":
                F.update({n: m for n, m in C.items() if n not in mv}); F.update(wires4(0)); P = finger(0, k); g = (man(P["pod"]) - mf.Manifold.cube((3.2, 4, 12.4)).translate((2.5, -36.9, -27.2))).to_mesh(); mv[f"pod:{k}"] = trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts).apply_transform(seat4(k))
            for d in (0, 1, 2, 4, 8, 14, 22, 32, 45, 60):
                for n, m in mv.items():
                    m = m.copy(); m.apply_translation(d * u)
                    for b in F: hit(f"{mode} {k}, {d} mm", n, b, vol(m, F[b]), max(1. if b.startswith("cable") else 0, allow(n.split(":")[0], b.split(":")[0])))
    if mode == "unit":                                                         # the drive unit (tail, plate, motor 5, coupling half) drops straight down
        F = {**frame(0), **{k: v for k, v in wires4(0).items() if k not in ("cable5", "cable0")}}; mv = [n for n in F if n.split(":")[0] in ("tail", "plate5", "servo5", "horn5", "badge5", "m3_unit")]
        for d in (0, .5, 1, 2, 4, 7, 12, 30):
            for n in mv:
                m = F[n].copy(); m.apply_translation((0, 0, -d))
                for b in F:
                    if b not in mv and not (n.startswith("m3")): hit(f"unit {d} mm", n, b, vol(m, F[b]))
    if mode == "build":                                                        # assembly order: each step lifted straight back off
        F = frame(0); G = lambda *n: [k for k in F if k.split(":")[0] in n]
        steps = [("bearing up into the shell", G("brg_low"), G("shell"), -1), ("cradle base down into the bearing", G("base_a"), G("shell", "brg_low"), 1), ("fixed palm and floor over it", G("palm_b", "floor_b", "brg_top"), G("shell", "base_a", "brg_low"), 1),
                 ("floor screws", G("m3_floor"), G("palm_b", "floor_b", "base_a"), 1), ("moving palm down the tube", G("palm_a"), G("palm_b", "floor_b", "brg_top", "base_a", "m3_floor"), 1), ("keeper and nut from below", G("keeper", "nut_m4"), G("base_a", "brg_low", "shell"), -1), ("center bolt", G("bolt_m4"), G("palm_a", "base_a", "keeper"), 1), ("motor 5 up to its plate", G("servo5"), G("plate5"), -1), ("coupling half onto the horn", G("horn5"), G("servo5", "plate5"), 1)]
        for t, mv, st, sg in steps:
            for d in (0, .5, 1, 2, 3, 5, 8, 12, 20, 35, 50, 62):
                for n in mv:
                    m = F[n].copy(); m.apply_translation((0, 0, sg * d))
                    for b in st: hit(f"{t}, {d} mm", n, b, vol(m, F[b]))
    if mode == "wires":
        L = {}
        for s in (-5, 0, 5):
            W = wires4(s); Hd = {**frame(s), **carts(s, 0)}
            for c, m in W.items():
                L.setdefault(c, []).append(round(length(m), 1))
                for n in Hd: hit(f"swing {s}", c, n, vol(m, Hd[n]), 6. if n.startswith("servo") else 1.)
            for a, b in itertools.combinations(W, 2): hit(f"swing {s}", a, b, vol(W[a], W[b]), 1.)
        print("cable lengths mm at -5, 0, +5 deg", L)
    print(mode, "hits:", check.bad)
