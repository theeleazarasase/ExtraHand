"""Two-rib pad: closed solid, seat fit, whole stroke, neighbors at every swing, and room left in the valley for round objects."""
import itertools; from check import *; import v4t_asm as A
r, f, d = mesh("pad_rib"), mesh("pad_dist"), mesh("dist"); print("closed", r.is_watertight, "bodies", r.body_count, "overlap with fingertip mm3", round(vol(r, d), 2), "(flat pad", round(vol(f, d), 2), ")")
import assembly; assembly._c["pad_dist"] = r                              # everything below sees the ribbed pad
n = 0
for a in (-20, 0, 15, 30, 45, 54, 68):
    F = finger(a)
    for b in F:
        if b != "pad_dist" and vol(F["pad_dist"], F[b]) > (3. if b in ("dist",) else .05): n += 1; print("HIT", a, b, round(vol(F["pad_dist"], F[b]), 2))
print("own finger hits", n); n = 0      # finger meeting finger is only the empty grip closing, so it is left out
for s in (-6, 0, 6):
    for a in (-20, 10, 32, 45, 54):
        P = A.carts(s, a, pods=False, only=(1, 2, 3, 4)); fr = A.frame(s)
        for k in (1, 2):
            p = P[f"pad_dist:{k}"]
            for b, m in {**P, **fr}.items():
                if not b.endswith(f":{k}") and b.split(":")[0] not in ("dist", "prox_n", "prox_p", "pad_dist", "pad_prox", "coupler") and not b.startswith(("pin_", "cap_", "brg_")) and vol(p, m) > .05: n += 1; print("HIT swing", s, "curl", a, k, b, round(vol(p, m), 2))
print("neighbor hits", n)
u, c = np.unique(r.edges_sorted, axis=0, return_counts=True); print('open edges', int((c != 2).sum()))
for R in (5, 10, 24, 27, 30): rib = math.sqrt((R + 2) ** 2 - 25); print(f"ball or rod across the pad, radius {R} mm: valley clearance {27.27 - 27.5 + rib - R + 0:.2f} mm")
