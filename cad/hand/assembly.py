"""Poses every v2 part. Returns {name: trimesh} in the hand frame; the finger parts follow params.pose()."""
import os, math, numpy as np, trimesh
from params import *
PD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts")
_c = {}
def mesh(n):
    if n not in _c: _c[n] = trimesh.load(os.path.join(PD, n + ".stl"), process=True)
    return _c[n].copy()
def T(x=0, y=0, z=0): M = np.eye(4); M[:3, 3] = (x, y, z); return M
def Ry(t):                                     # rotation in the (x, z) plane, positive curls +z toward -x
    c, s = math.cos(t), math.sin(t); M = np.eye(4); M[0, 0], M[0, 2], M[2, 0], M[2, 2] = c, -s, s, c; return M
def Rz(d): return trimesh.transformations.rotation_matrix(math.radians(d), (0, 0, 1))
def about(t, a, b): return T(b[0], 0, b[1]) @ Ry(t) @ T(-a[0], 0, -a[1])
def cylm(c, r, y0, y1, n=32): m = trimesh.creation.cylinder(r, y1 - y0, sections=n); m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))); m.apply_translation((c[0], (y0 + y1) / 2, c[1])); return m
def ringm(c, ro, ri, y0, y1): m = trimesh.creation.annulus(ri, ro, y1 - y0, sections=40); m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (1, 0, 0))); m.apply_translation((c[0], (y0 + y1) / 2, c[1])); return m
def finger(deg, k=1):
    """Parts of one module in the finger frame at proximal angle deg."""
    p0, p = pose(0), pose(deg); th, q = p["th"], p["q"]
    Mp = about(th, P1, P1); Md = about(th + q, p0["P2"], p["P2"])
    ang = lambda a, b: math.atan2(b[1] - a[1], b[0] - a[0])
    Mc = about(ang(p["B0"], p["D"]) - ang(p0["B0"], p0["D"]), p0["B0"], p["B0"]); Ml = about(ang(p["C"], p["K"]) - ang(p0["C"], p0["K"]), p0["C"], p["C"])
    Mh = about(th, O, O); out = {}
    def add(n, m, M=np.eye(4)): m = m.copy(); m.apply_transform(M); out[n] = m
    add("carrier", mesh("carrier")); add("servo", mesh("servo")); add("pod", mesh("pod")); m = mesh(f"badge{k}"); m.apply_translation((O[0], YE, O[1])); add("badge", m)
    for n in ("prox_n", "prox_p", "pad_prox"): add(n, mesh(n), Mp)
    for n in ("dist", "pad_dist"): add(n, mesh(n), Md)
    add("coupler", mesh("coupler"), Mc); add("link", mesh("link"), Ml)
    for n, c, y0, y1, M in (("pin_P1", P1, -8, 8, np.eye(4)), ("pin_B0", B0W, -5.7, 2.3, np.eye(4)), ("pin_K", p0["K"], -8, 8, Mp), ("pin_P2", p0["P2"], -8, 8, Md), ("pin_D", p0["D"], -5.5, 4.5, Md)):
        add(n, cylm(c, 1.49, y0, y1), M)
    for n, c, M in (("P1", P1, Mp), ("P2", p0["P2"], Mp)):
        add(f"brg_{n}n", ringm(c, 3, 1.5, CHEEK_N[1] - 2.5, CHEEK_N[1]), M); add(f"brg_{n}p", ringm(c, 3, 1.5, CHEEK_P[0], CHEEK_P[0] + 2.5), M)
    add("brg_K", ringm(p0["K"], 4, 1.5, *LINK), Ml); add("brg_C", ringm(p0["C"], 4, 1.5, *LINK), Ml)
    hd = trimesh.util.concatenate([cylm(p0["C"], 2.85, LINK[1], LINK[1] + 1.65), cylm(p0["C"], 1.45, HORN_FACE - 2.4, LINK[1]), ringm(p0["C"], 3.05, 1.5, HORN_FACE + .02, LINK[0])])
    add("horn_screw", hd, Mh)
    for n, c in (("P1", P1), ("P2", p0["P2"])):
        m = mesh("cap"); m.apply_translation((c[0], -W / 2, c[1])); add(f"cap_{n}n", m, Mp)
        m = mesh("cap"); m.apply_transform(Rz(180)); m.apply_translation((c[0], W / 2, c[1])); add(f"cap_{n}p", m, Mp)
    return out
# ───────── wiring: stock 3-wire bus cables, socket to socket. Finger-frame points for the two plugs, then hand-frame ring under the cartridges ─────────
GR = 15.0                                                             # radius of the cable groove in the wrist
def smooth_path(P, r=3.0, n=7):                                       # round the corners of a polyline
    P = [np.array(p, float) for p in P]; out = [P[0]]
    for a, b, c in zip(P, P[1:], P[2:]):
        u, v = (a - b) / np.linalg.norm(a - b), (c - b) / np.linalg.norm(c - b); d = min(r, .45 * np.linalg.norm(a - b), .45 * np.linalg.norm(c - b)); s, e = b + u * d, b + v * d
        for t in np.linspace(0, 1, n): out.append((1 - t) ** 2 * s + 2 * t * (1 - t) * b + t * t * e)
    return np.array(out + [P[-1]])
def tube(P, r=1.45, n=14):
    P = smooth_path(P); T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]; up = np.array([.3, .2, 1.]); V = []
    for p, t in zip(P, T): a = np.cross(t, up); a /= np.linalg.norm(a); b = np.cross(t, a); up = b if b @ up > 0 else -b; V += [p + r * (a * math.cos(w) + np.cross(t, a) * math.sin(w)) for w in np.linspace(0, 2 * math.pi, n, endpoint=False)]
    m = len(P); F = [[i * n + j, i * n + (j + 1) % n, (i + 1) * n + j] for i in range(m - 1) for j in range(n)] + [[i * n + (j + 1) % n, (i + 1) * n + (j + 1) % n, (i + 1) * n + j] for i in range(m - 1) for j in range(n)]
    V += [P[0], P[-1]]; F += [[len(V) - 2, (j + 1) % n, j] for j in range(n)] + [[len(V) - 1, (m - 1) * n + j, (m - 1) * n + (j + 1) % n] for j in range(n)]; M = trimesh.Trimesh(V, F, process=True); M.fix_normals(); return M
def drop(nf, k, side):                                                # from a servo socket, down behind the motor, into the wrist
    x = 12.6 if side == 0 else 21.4; M = seat(nf, k); xe = 8.5 if side == 0 else 13.5
    L = [(x, -38.2, -40.0), (x, -44.2, -40.0), (x, -44.2, -54.3), (x, -37.0, -55.4), (xe + 1, -26.0, -55.3), (xe, -21.5, -58.4)]; return [tuple((M @ np.array([*p, 1.]))[:3]) for p in L]
def wires(nf, loop=True):
    """cable0: controller -> cartridge 1. cable k: cartridge k -> k + 1. loop (optional): last cartridge -> controller, so one bad plug cannot take the others down."""
    out = {}; H = HANDS[nf]; pol3 = lambda a, r, z: (r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z); ang = lambda p: math.degrees(math.atan2(p[1], p[0]))
    def ring(a0, a1): n = max(2, int(abs(a1 - a0) / 9)); return [pol3(a, GR, -58.6) for a in np.linspace(a0, a1, n + 1)]
    ex = H["angles"][0] + H["exit"]
    def out_(da): M = Rz(ex); return [tuple((M @ np.array([*p, 1.]))[:3]) for p in ((62, da, -64.5), (19.0, da, -64.5), (19.0, da, -58.6))]
    def up(a, ref): return a + 360 * math.ceil((ref - a) / 360)
    B = drop(nf, 0, 0); a1 = up(ang(B[-1]), ex); out["cable0"] = tube(out_(2.3) + ring(ex + 13, a1 - 4) + B[::-1])
    for k in range(nf - 1): A, B = drop(nf, k, 1), drop(nf, k + 1, 0); a0 = ang(A[-1]); out[f"cable{k + 1}"] = tube(A + ring(a0 + 4, up(ang(B[-1]), a0) - 4) + B[::-1])
    if loop: A = drop(nf, nf - 1, 1); a0 = ang(A[-1]); e = up(ex, a0); out["loop"] = tube(A + ring(a0 + 4, e - 13) + out_(-2.3)[::-1])
    return out
BODY = ("palm", "wrist", "collar", "palm_pad")
def body(nf): return {n: mesh(n if n == "palm_pad" else f"{n}{nf}") for n in BODY}
def seat(nf, k): H = HANDS[nf]; return Rz(H["angles"][k]) @ T(H["dx"])             # cartridge k: finger frame -> hand frame
def hand(degs=0, nf=4, pods=True, modules=None):
    out = {}; degs = [degs] * nf if np.isscalar(degs) else degs
    for k in range(nf) if modules is None else modules:
        for n, m in finger(degs[k], k + 1).items():
            if pods or n not in ("pod", "badge"): m.apply_transform(seat(nf, k)); out[f"{n}:{k}"] = m
    out.update(body(nf)); return out
