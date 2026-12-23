"""
Print-ready finger parts from the offline build of the CAD feature list (same geometry as the Fusion model).
  ../.venv/bin/python export_print.py   -> out/print/<part>.stl  (one copy each, on z = 0, in print orientation)
                                         out/print/extrahand_fingers_rigid.3mf  (3 fingers: 3 base, 3 prox, 3 dist)
                                         out/print/extrahand_fingers_pads_TPU.3mf (6 pads)
  The 3MF files open in Bambu Studio (or any slicer) with every part as its own object, laid out to fit a
  180 x 180 mm bed (A1 mini) and centred there, so they also sit on a 256 mm bed.

Orientation:
  base        upright, shaft down: keeps the Ø5 bearing shaft and the Ø1.5 tendon bore round. Support under the collar.
  prox, dist  dorsal face down: the clevis slots print as clean vertical walls. The band anchors stand on the bed;
              tree supports (touching the bed only) under the dorsal face and the knuckles.
  pads        domed; flat back down, dome up. TPU 95A; the holes in the back press onto pegs on the link (no glue).
"""
import os, math, json, zipfile
import numpy as np, trimesh
import preview as pv

HERE = os.path.dirname(os.path.abspath(__file__))

def write_3mf(path, objects):
    """Minimal 3MF (core spec): one object per (name, mesh), each a build item at its own position (mm)."""
    obj_xml, items = [], []
    for i, (name, m) in enumerate(objects, start=1):
        v = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in m.vertices)
        t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
        obj_xml.append(f'<object id="{i}" name="{name}" type="model"><mesh><vertices>{v}</vertices>'
                       f'<triangles>{t}</triangles></mesh></object>')
        items.append(f'<item objectid="{i}"/>')
    model = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<resources>{"".join(obj_xml)}</resources><build>{"".join(items)}</build></model>')
    types = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
             '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
             '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
            '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", types); z.writestr("_rels/.rels", rels); z.writestr("3D/3dmodel.model", model)
OUT = os.path.join(HERE, "out", "print")
DORSAL_DOWN = trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0])     # +x (dorsal) -> -z
PALMAR_DOWN = trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0])    # +x -> +z: pad face down, pegs up

PARTS = {  # part: (component, orientation, qty, material)
    "base":     ("base", np.eye(4), 3, "PETG or PLA+, 0.12-0.16 mm layers, 4 walls"),
    "prox":     ("prox", DORSAL_DOWN, 3, "PETG or PLA+, 0.16 mm layers, 4 walls, 40 % gyroid"),
    "dist":     ("dist", DORSAL_DOWN, 3, "PETG or PLA+, 0.16 mm layers, 4 walls, 40 % gyroid"),
    "prox_pad": ("prox", DORSAL_DOWN, 3, "TPU 95A, flat back down, dome up; presses onto the link's pegs (no glue)"),
    "dist_pad": ("dist", DORSAL_DOWN, 3, "TPU 95A, flat back down, dome up; presses onto the link's pegs (no glue)"),
}

if __name__ == "__main__":
    G, frames, p = pv.build()
    os.makedirs(OUT, exist_ok=True)
    for f in os.listdir(OUT):
        if f.endswith(".stl"): os.remove(os.path.join(OUT, f))
    sheet = {}
    for part, (comp, T, qty, mat) in PARTS.items():
        m = next(b.mesh for kind, pt, b in G.tags[comp] if pt == part).copy()
        m.apply_transform(T); m.apply_translation(-m.bounds[0] * [0, 0, 1] - [*m.bounds.mean(axis=0)[:2], 0])
        m.export(os.path.join(OUT, f"{part}.stl"))
        ext = m.bounds[1] - m.bounds[0]
        sheet[part] = dict(qty=qty, material=mat, size_mm=[round(float(x), 1) for x in ext],
                           volume_cm3=round(abs(m.volume) / 1000, 2), watertight=bool(m.is_watertight))
        print(f"{part:9} x{qty}  {ext[0]:5.1f} x {ext[1]:5.1f} x {ext[2]:5.1f} mm  {abs(m.volume) / 1000:5.2f} cm3  "
              f"watertight {m.is_watertight}  {mat}")
    json.dump(sheet, open(os.path.join(OUT, "print_sheet.json"), "w"), indent=1)

    # plates: columns of parts, 3 rows (one per finger), 10 mm gaps for tree supports
    def plate(columns, fn, pitch):
        x = 0.0; placed = []
        for part in columns:
            m0 = trimesh.load(os.path.join(OUT, f"{part}.stl")); w = m0.extents[0]
            for k in range(3):
                m = m0.copy(); m.apply_translation([x + w / 2, k * pitch, 0]); placed.append((f"{part}_{k + 1}", m))
            x += w + 10
        allb = np.vstack([m.bounds for _, m in placed]); c = (allb.min(axis=0) + allb.max(axis=0)) / 2
        for name, m in placed:
            m.apply_translation([90 - c[0], 90 - c[1], 0])
        allb = np.vstack([m.bounds for _, m in placed])
        write_3mf(os.path.join(OUT, fn), placed)
        print(f"{fn}: {len(placed)} objects, footprint {allb[:, 0].max() - allb[:, 0].min():.0f} x "
              f"{allb[:, 1].max() - allb[:, 1].min():.0f} mm, x {allb[:, 0].min():.0f}..{allb[:, 0].max():.0f}, "
              f"y {allb[:, 1].min():.0f}..{allb[:, 1].max():.0f}")
    plate(["prox", "dist", "base"], "extrahand_fingers_rigid.3mf", 26.0)
    plate(["prox_pad", "dist_pad"], "extrahand_fingers_pads_TPU.3mf", 20.0)
    print("wrote", OUT)
