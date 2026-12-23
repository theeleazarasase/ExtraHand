"""Every printed part must be one closed 2-manifold."""
import glob, os, numpy as np, trimesh
bad = 0
for f in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts", "*.stl"))):
    n = os.path.basename(f)[:-4]
    if n == "servo": continue
    m = trimesh.load(f, process=True); m.merge_vertices(); e, c = np.unique(m.edges_sorted, axis=0, return_counts=True); x = e[c != 2]
    ok = m.is_watertight and not len(x) and m.body_count == 1; bad += not ok
    print(f"{n:12} {'ok' if ok else 'BAD'} bodies {m.body_count} open/shared edges {len(x)}", [m.vertices[i].round(2).tolist() for i in x[:4].ravel()] if len(x) else "")
print("bad", bad)
# fingertip: each layer of the mesh must match the section it was drawn from
import sys; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from build import *; import manifold3d as mf
m = trimesh.load(os.path.join(OUT, "dist.stl")); m.merge_vertices(); M = mf.Manifold(mf.Mesh(m.vertices.astype(np.float32), m.faces.astype(np.uint32)))
lay = lambda y: M.rotate((90, 0, 0)).slice(-y)                       # y layer as an (x, z) section, mirrored in z
for y in (-7.5, .3, 7.5):
    q = lay(y); b = q.bounds(); print(f"fingertip layer y {y}: area {q.area():.0f} mm2, bounds {[round(v, 1) for v in b]}")
