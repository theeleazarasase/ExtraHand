"""Interference: every part pair inside a module over the stroke, then module vs body, then drawer pull-out. Exact boolean volumes (manifold)."""
import os, sys, math, itertools, numpy as np, trimesh, manifold3d as mf
from assembly import *
def moved(m, a): m = m.copy(); m.apply_transform(Rz(a)); return m
def man(m): return mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
def vol(a, b):
    A, B = a.bounds, b.bounds
    if (A[0] > B[1]).any() or (B[0] > A[1]).any(): return 0.
    return (man(a) ^ man(b)).volume()
def allow(a, b):                               # overlap each intended fit may have, mm3; anything above it is a blockage
    s = a + b; n = {a.split("_")[0], b.split("_")[0]}
    if "badge" in s and "pod" in s: return .8     # badge spigot
    if "cap" in s and "prox" in s: return .3   # cap spigot in the punch hole
    if "horn_screw" in s and "servo" in s: return 16.   # M3 thread in the servo horn (the horn mesh does not turn with the screw, so up to the full shank)
    if ("pin_" in a) != ("pin_" in b): return 2.5     # steel dowel pressed in PETG
    if "pad" in n and ("dist" in n or "prox" in n) and not ("prox" in s and "dist" in s): return 3.   # TPU peg press
    return .05
def smooth_path_len(m): V = m.vertices; n = 14; k = (len(V) - 2) // n; return np.array([V[i * n:(i + 1) * n].mean(0) for i in range(k)])
bad = 0
def rep(tag, a, b, v):
    global bad
    if v > .05: bad += 1; print(f"  HIT {tag}: {a} x {b} {v:.2f} mm3")
if __name__ == "__main__":
    mode = sys.argv[1]; nf = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    if mode == "stroke":
        for d in (-20, -10, 0, 15, 30, 45, 58, 68):
            f = finger(d)
            for a, b in itertools.combinations(f, 2):
                v = vol(f[a], f[b])
                if v > allow(a, b): rep(f"{d} deg", a, b, v)
    I = np.linalg.inv
    def there(m, M): m = m.copy(); m.apply_transform(M); return m
    if mode == "body":                         # frame against itself and against one cartridge
        B = body(nf)
        for a, b in itertools.combinations(B, 2): rep("frame", a, b, vol(B[a], B[b]))
        B = {n: there(m, I(seat(nf, 0))) for n, m in B.items()}
        for d in (-20, 0, 45, 68):
            for n, m in finger(d).items():
                for b in B: rep(f"{d} deg", n, b, vol(m, B[b]))
    if mode == "wires":                        # every cable, 2.9 mm across, against every part except the servo socket it plugs into
        W = wires(nf); Hd = hand(0, nf)
        for c, m in W.items():
            for n in Hd:
                v = vol(m, Hd[n])
                if v > (6. if n.startswith("servo") else 1.): rep("wire", c, n, v)
        for a, b in itertools.combinations(W, 2):
            if vol(W[a], W[b]) > 1.: rep("wire", a, b, vol(W[a], W[b]))
        print("cable lengths mm", {c: round(float(np.linalg.norm(np.diff(smooth_path_len(m), axis=0), axis=1).sum())) for c, m in W.items()})
    if mode == "dock":                         # both boards, with room for their parts, in the closed dock
        D = {n: trimesh.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts", n + ".stl")) for n in ("dock", "dock_lid")}; rep("dock", "dock", "dock_lid", vol(D["dock"], D["dock_lid"]))
        for n, L, Wd in (("Bus Servo Adapter", 42, 33), ("ESP32 driver", 65, 30)):
            b = trimesh.creation.box((L, Wd, 15)); b.apply_translation((-14, 0, 14.6)); [rep("dock", n, k, vol(b, m)) for k, m in D.items()]
        sw = trimesh.creation.box((13, 19, 27)); sw.apply_translation((36.2, 0, 17.6)); [rep("dock", "switch", k, vol(sw, m)) for k, m in D.items()]
    if mode == "near":                         # cartridge against the next one (and the one across, for four), each at several angles
        AN = (-20, 10, 40, HANDS[nf]["close"])
        for k in range(1, nf - 1):
            N = {e: {n: there(m, I(seat(nf, 0)) @ seat(nf, k)) for n, m in finger(e).items()} for e in AN}
            for d in AN:
                f = finger(d)
                for e in N:
                    for a in f:
                        for b in N[e]:
                            if not ({a, b} & {"pod", "badge", "carrier", "servo", "link", "horn_screw"}): continue     # finger meeting finger is just the grip closing
                            rep(f"slot {k}, {d}/{e} deg", a, b, vol(f[a], N[e][b]))
    if mode in ("podoff", "pull", "jam"):      # podoff: housing slides off. pull: then the cartridge slides out. jam: it still slides out with its finger stuck shut
        W = {n: there(m, I(seat(nf, 0))) for n, m in body(nf).items()}
        for k in range(1, nf):
            for n, m in finger(-20 if mode == "jam" else 0).items(): W[f"{n}:{k}"] = there(m, I(seat(nf, 0)) @ seat(nf, k))
        f = finger(HANDS[nf]["close"] if mode == "jam" else 0); mv = {n: m for n, m in f.items() if (n in ("pod", "badge")) == (mode == "podoff")}
        if mode == "podoff":                   # the snap arm bends 0.7 mm out of the way, so it is left out of the slide
            W.update({n: m for n, m in f.items() if n not in mv})
            W.update({n: there(m, I(seat(nf, 0))) for n, m in wires(nf).items()})
            q = man(mv["pod"]) - mf.Manifold.cube((3.2, 4, 12.4)).translate((2.5, -36.9, -27.2)); g = q.to_mesh(); mv["pod"] = trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts)
        for s in (0, 1, 2, 3, 5, 8, 12, 16, 22, 30, 38, 48, 60):
            for n, m in mv.items():
                m = m.copy(); m.apply_translation((s, 0, 0))
                for b in W: rep(f"{mode} {s} mm", n, b, max(0, vol(m, W[b]) - (1. if b.startswith(("cable", "loop")) else allow(n, b)) + .05))
    if mode == "fit":                          # finger opened like a book: +y half slides on over pins and bearings; bearings enter their half from the parting face
        f = finger(0); p, n = f["prox_p"], f["prox_n"]
        for s in (0, .5, 1, 2, 4, 8, 12, 16):
            q = p.copy(); q.apply_translation((0, s, 0))
            for k in ("pin_P1", "pin_P2", "pin_K", "link", "dist", "carrier", "coupler", "brg_K", "prox_n"):
                v = vol(q, f[k])
                if v > (2.5 if "pin" in k else .05): rep(f"half on, {s} mm out", "prox_p", k, v)
            for k in ("brg_P1p", "brg_P2p"):
                b = f[k].copy(); b.apply_translation((0, -s if s <= 8 else -8, 0)); rep(f"bearing in, {s} mm", k, "prox_p", vol(b, p))
            for k in ("brg_P1n", "brg_P2n"):
                b = f[k].copy(); b.apply_translation((0, s if s <= 8 else 8, 0)); rep(f"bearing in, {s} mm", k, "prox_n", vol(b, n))
            b = f["pin_K"].copy(); b.apply_translation((0, s, 0)); v = vol(b, n)
            if v > 2.5: rep(f"pin K in, {s} mm", "pin_K", "prox_n", v)
    print(mode, sys.argv[2] + "-slot" if len(sys.argv) > 2 else "cartridge", "hits:", bad)
