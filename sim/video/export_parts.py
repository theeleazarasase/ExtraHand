"""Merge the CAD parts of each hand into one mesh per moving group and color, for Blender."""
import os, sys, json; HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "..", "cad", "hand")); sys.dont_write_bytecode = True
from assembly import *
OUT = os.path.join(HERE, "mesh"); os.makedirs(OUT, exist_ok=True)
MAT = dict(carrier="metal", collar="metal", badge="metal", coupler="metal", link="metal", cap="metal", pin="steel", brg="steel", horn="steel", servo="black", pad="rubber", palm_pad="rubber")
GRP = dict(prox_n="p", prox_p="p", pad_prox="p", pin_K="p", dist="d", pad_dist="d", pin_P2="d", pin_D="d", coupler="c", link="l", brg_K="l", brg_C="l", horn_screw="h")
mat = lambda n: MAT.get(n) or MAT.get(n.split("_")[0]) or ("metal" if n.startswith("badge") else "shell")
def grp(n): return "p" if n.startswith(("cap_", "brg_P")) else GRP.get(n, "s")
def save(L, name): trimesh.util.concatenate(L).export(os.path.join(OUT, name + ".stl"))
for k in range(4):
    G = {}
    for n, m in finger(0, k + 1).items():
        if grp(n) == "s" and k == 0 or grp(n) != "s" and k == 0 or n == "badge": G.setdefault((grp(n) if n != "badge" else f"b{k}", mat(n)), []).append(m)
    for (g, c), L in G.items(): save(L, f"finger_{g}_{c}")
for nf in (3, 4):
    G = {}
    for n, m in body(nf).items(): G.setdefault(mat(n), []).append(m)
    for n, m in wires(nf, loop=False).items():
        if n != "cable0": G.setdefault("cable", []).append(m)
    for c, L in G.items(): save(L, f"body{nf}_{c}")
    print(nf, {n: m.bounds.round(1).tolist() for n, m in body(nf).items()})
print(sorted(os.listdir(OUT)))
