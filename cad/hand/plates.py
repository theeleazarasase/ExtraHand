"""extraHand v2 print plates: Bambu P2S 0.4, PETG Basic (plus a TPU 95A plate in its own file), unsliced.
Run: ~/miniforge3/envs/cadquery/bin/python plates.py petg|tpu"""
import sys, os, math, uuid, zipfile, json
import numpy as np, trimesh as tm
from xml.sax.saxutils import escape

H = os.path.dirname(os.path.abspath(__file__)); W2 = os.path.expanduser('~/Downloads/Wonder_2.0_Robot'); KIND = sys.argv[1]; NF = int(sys.argv[2]) if len(sys.argv) > 2 else 4; VER = {3: "V2", 4: "V3"}[NF]
OUT = os.path.join(H, 'plates'); os.makedirs(os.path.join(OUT, 'stl'), exist_ok=True)
BED, MARGIN, GAP = 256.0, 5.0, 8.0
CFG = os.path.join(W2, 'cad', 'build', 'bambu_P2S_PETG_project_settings.config')
# name: (plate, walls, infill %, pose)  pose 'asis' = as modelled (z min on the bed), 'best' = least >45 deg overhang
# part: (plate, copies, walls, infill %, pose)
Q = {'petg': {f'palm{NF}': (1, 1, 5, 40, (0, 0, 1)), f'wrist{NF}': (1, 1, 5, 40, 'asis'), 'dock': (1, 1, 4, 20, 'asis'), 'dock_lid': (1, 1, 4, 20, (0, 0, 1)), 'pod': (2, NF, 4, 30, 'best'),
              'prox_n': (3, NF, 5, 60, (0, -1, 0)), 'prox_p': (3, NF, 5, 60, (0, 1, 0)), 'dist': (3, NF, 5, 60, (0, 1, 0)),
              'carrier': (4, NF, 6, 60, (0, 1, 0)), 'link': (5, NF, 6, 100, (0, 1, 0)), 'coupler': (5, NF, 6, 100, (0, 1, 0)), 'cap': (5, 4 * NF, 4, 100, (0, 1, 0)),
              f'collar{NF}': (5, 1, 4, 100, 'asis'), **{f'badge{k}': (5, 1, 4, 100, (0, 1, 0)) for k in range(1, NF + 1)}},
     'tpu': {'pad_prox': (1, NF, 4, 30, 'best'), 'pad_dist': (1, NF, 4, 30, 'best'), 'palm_pad': (1, 1, 4, 30, 'asis')},
     'rib': {'pad_rib': (1, NF, 4, 30, 'best'), 'pad_dist': (1, 1, 4, 30, 'best')},
     'one': {'pod': (1, 1, 4, 30, 'best'), 'prox_n': (1, 1, 5, 60, (0, -1, 0)), 'prox_p': (1, 1, 5, 60, (0, 1, 0)), 'dist': (1, 1, 5, 60, (0, 1, 0)), 'carrier': (1, 1, 6, 60, (0, 1, 0)),
             'link': (1, 2, 6, 100, (0, 1, 0)), 'coupler': (1, 2, 6, 100, (0, 1, 0)), 'cap': (1, 5, 4, 100, (0, 1, 0)), 'badge1': (1, 1, 4, 100, (0, 1, 0)), 'coupon': (1, 1, 5, 60, 'asis')}}[KIND]
PLATE_NAMES = {'petg': {1: 'Palm, wrist and controller dock (black)', 2: f'Housings x{NF} (black)', 3: f'Fingers x{NF} (black)', 4: f'Servo carriers x{NF} (silver)', 5: 'Links, caps, badges, collar (silver)'}, 'tpu': {1: 'Grip pads (TPU 95A)'}, 'rib': {1: 'Two-rib fingertip pads x4 and one flat pad (TPU 95A)'}, 'one': {1: 'First cartridge and fit coupon'}}[KIND]
SPEC = {f'{n}_{k + 1}' if v[1] > 1 else n: (v[0], *v[2:]) for n, v in Q.items() for k in range(v[1])}


def settings():
    """Project settings. PETG as saved; the pad plates get the Generic TPU preset that ships with Bambu Studio."""
    c = json.load(open(CFG))
    if KIND in ('tpu', 'rib'):
        R = '/Applications/BambuStudio.app/Contents/Resources/profiles/BBL/filament/'

        def flat(n):
            d = json.load(open(R + n + '.json')); b = flat(d['inherits']) if d.get('inherits') else {}
            for i in d.get('include', []): b.update(flat(i))
            b.update(d); return b
        n = 'Generic TPU @BBL P2S'; t = flat(n)
        for k, v in t.items():
            if k in c and k not in ('name', 'from', 'version', 'type', 'inherits', 'include'): c[k] = v[:1] if isinstance(v, list) and isinstance(c[k], list) else v
        c.update(filament_settings_id=[n], filament_ids=[t['filament_id']])
    return json.dumps(c, indent=4)


def load(p):
    m = tm.load(p, force='mesh'); m.merge_vertices(); return m


def down(m, n):
    m = m.copy(); m.apply_transform(tm.geometry.align_vectors(np.asarray(n, float) / np.linalg.norm(n), [0, 0, -1])); return m


def overhang(m):
    z0 = m.bounds[0][2]; s = (m.face_normals[:, 2] < -0.7072) & (m.triangles_center[:, 2] > z0 + 0.3)
    return float(m.area_faces[s].sum())


def best_pose(m):
    c = [down(m, n) for n in ([0, 0, -1], [0, 0, 1], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0])]
    return min(c, key=lambda q: (overhang(q), q.extents[2]))


def min_footprint(m):
    hull = m.convex_hull.vertices[:, :2]; best = None
    for a in np.radians(np.arange(0, 180, 1.0)):
        c, s = math.cos(a), math.sin(a); p = hull @ np.array([[c, -s], [s, c]]).T; e = p.max(0) - p.min(0)
        if best is None or e[0] * e[1] < best[0] - 1e-6: best = (e[0] * e[1], a, e)
    a = best[1] + (math.pi / 2 if best[2][1] > best[2][0] else 0)
    m = m.copy(); m.apply_transform(tm.transformations.rotation_matrix(a, [0, 0, 1])); m.apply_translation(-m.bounds[0]); return m


class Bin:
    def __init__(s):
        W = BED - 2 * MARGIN + GAP; s.free = [(0.0, 0.0, W, W)]
    def find(s, w, h):
        best = None
        for (fx, fy, fw, fh) in s.free:
            for rw, rh, rot in ((w, h, False), (h, w, True)):
                if rw <= fw + 1e-9 and rh <= fh + 1e-9:
                    sc = (min(fw - rw, fh - rh), max(fw - rw, fh - rh))
                    if best is None or sc < best[0]: best = (sc, fx, fy, rw, rh, rot)
        return best
    def place(s, x, y, w, h):
        new = []
        for (fx, fy, fw, fh) in s.free:
            if x >= fx + fw or x + w <= fx or y >= fy + fh or y + h <= fy: new.append((fx, fy, fw, fh)); continue
            if x > fx: new.append((fx, fy, x - fx, fh))
            if x + w < fx + fw: new.append((x + w, fy, fx + fw - x - w, fh))
            if y > fy: new.append((fx, fy, fw, y - fy))
            if y + h < fy + fh: new.append((fx, y + h, fw, fy + fh - y - h))
        s.free = [a for a in new if not any(a != b and a[0] >= b[0] and a[1] >= b[1] and a[0] + a[2] <= b[0] + b[2] and a[1] + a[3] <= b[1] + b[3] for b in new)]


placed, bins = [], {}
for name, (pl, walls, inf, pose) in sorted(SPEC.items(), key=lambda kv: kv[1][0]):
    base = name if name in Q else name.rsplit('_', 1)[0]
    m = load(os.path.join(H, 'parts', base + '.stl'))
    m = best_pose(m) if pose == 'best' else m.copy() if pose == 'asis' else down(m, pose)
    m.apply_translation([0, 0, -m.bounds[0][2]]); m = min_footprint(m)
    assert m.extents[2] <= 250, name
    b = bins.setdefault(pl, Bin()); w, h = m.extents[0] + GAP, m.extents[1] + GAP
    f = b.find(w, h); assert f, f'{name} does not fit plate {pl}'
    _, x, y, rw, rh, rot = f; b.place(x, y, rw, rh)
    if rot: m.apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [0, 0, 1])); m.apply_translation(-m.bounds[0])
    m.apply_translation([MARGIN + x, MARGIN + y, 0])
    lo, hi = m.bounds; assert lo[0] >= 0 and lo[1] >= 0 and hi[0] <= BED and hi[1] <= BED, name
    _u, _c = np.unique(m.edges_sorted, axis=0, return_counts=True)
    assert m.is_watertight and m.is_winding_consistent and (_c == 2).all() and m.body_count == 1 and m.volume > 0, f'{name}: not a closed 2-manifold'
    placed.append(dict(name=name, plate=pl, mesh=m, walls=walls, infill=inf, overhang=overhang(m)))
    tm.Trimesh(m.vertices - [*m.bounds[0][:2], 0], m.faces).export(os.path.join(OUT, 'stl', base + '.stl'))

plates = sorted(bins); cols = 3
def plate_origin(i): return np.array([(i % cols) * BED * 1.2, -(i // cols) * BED * 1.2, 0.0])
objs, items, cfg, subs = [], [], [], {}
for k, p in enumerate(placed):
    mid, oid = 2 * k + 1, 2 * k + 2; m = p['mesh']; o = plate_origin(plates.index(p['plate']))
    c = m.bounds.mean(0); c[2] = m.bounds[0, 2]; local = m.vertices - c
    pts = ''.join('<vertex x="%.5f" y="%.5f" z="%.5f"/>' % tuple(q) for q in local)
    tri = ''.join('<triangle v1="%d" v2="%d" v3="%d"/>' % tuple(f) for f in m.faces)
    subs[f'3D/Objects/object_{mid}.model'] = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n'
        ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n'
        f'  <object id="{mid}" p:UUID="{uuid.uuid4()}" type="model"><mesh><vertices>{pts}</vertices><triangles>{tri}</triangles></mesh></object>\n'
        ' </resources>\n <build/>\n</model>\n')
    objs.append(f'  <object id="{oid}" p:UUID="{uuid.uuid4()}" type="model">\n   <components>\n'
                f'    <component p:path="/3D/Objects/object_{mid}.model" objectid="{mid}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n   </components>\n  </object>')
    t = c + o
    items.append(f'  <item objectid="{oid}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 {t[0]:.5f} {t[1]:.5f} {t[2]:.5f}" printable="1"/>')
    cfg.append(f'  <object id="{oid}">\n    <metadata key="name" value="{escape(p["name"])}"/>\n    <metadata key="extruder" value="1"/>\n'
               f'    <metadata key="wall_loops" value="{p["walls"]}"/>\n    <metadata key="sparse_infill_density" value="{p["infill"]}%"/>\n'
               f'    <metadata key="sparse_infill_pattern" value="gyroid"/>\n'
               f'    <metadata face_count="{len(m.faces)}"/>\n    <part id="{mid}" subtype="normal_part">\n      <metadata key="name" value="{escape(p["name"])}"/>\n'
               f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
               f'      <mesh_stat face_count="{len(m.faces)}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>\n  </object>')
for i, pl in enumerate(plates):
    inst = ''.join(f'    <model_instance>\n      <metadata key="object_id" value="{2 * k + 2}"/>\n      <metadata key="instance_id" value="0"/>\n'
                   f'      <metadata key="identify_id" value="{1000 + k}"/>\n    </model_instance>\n' for k, p in enumerate(placed) if p['plate'] == pl)
    cfg.append(f'  <plate>\n    <metadata key="plater_id" value="{i + 1}"/>\n    <metadata key="plater_name" value="{escape(PLATE_NAMES[pl])}"/>\n    <metadata key="locked" value="false"/>\n{inst}  </plate>')
cfg.append('  <assemble>\n' + ''.join(f'   <assemble_item object_id="{2 * k + 2}" instance_id="0" transform="1 0 0 0 1 0 0 0 1 0 0 0" offset="0 0 0" />\n' for k in range(len(placed))) + '  </assemble>')
NS = ('xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
      'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"')
model = ('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" ' + NS + '>\n'
         ' <metadata name="Application">BambuStudio-02.07.00.55</metadata>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n'
         ' <metadata name="Title">extraHand ' + VER + '</metadata>\n'
         ' <resources>\n' + '\n'.join(objs) + '\n </resources>\n <build>\n' + '\n'.join(items) + '\n </build>\n</model>\n')
ct = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
      ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
      ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n <Default Extension="png" ContentType="image/png"/>\n</Types>\n')
REL = '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n{}</Relationships>\n'
VER = 'V4T' if KIND == 'rib' else VER
F3 = os.path.join(OUT, f'extraHand_{VER}_P2S_' + dict(petg='PETG', tpu='TPU95A', rib='TPU95A_two_rib_pads', one='PETG_FIRST_CARTRIDGE')[KIND] + '.3mf' if KIND != 'one' else 'extraHand_P2S_PETG_first_cartridge.3mf')
with zipfile.ZipFile(F3, 'w', zipfile.ZIP_DEFLATED) as z:
    z.writestr('[Content_Types].xml', ct)
    z.writestr('_rels/.rels', REL.format(' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'))
    z.writestr('3D/3dmodel.model', model)
    z.writestr('3D/_rels/3dmodel.model.rels', REL.format(''.join(f' <Relationship Target="/{n}" Id="rel-{i + 1}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n' for i, n in enumerate(subs))))
    z.writestr('Metadata/project_settings.config', settings())
    for n, txt in subs.items(): z.writestr(n, txt)
    z.writestr('Metadata/model_settings.config', '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n' + '\n'.join(cfg) + '\n</config>\n')
rep = [dict(plate=p['plate'], plate_name=PLATE_NAMES[p['plate']], name=p['name'], extents_mm=p['mesh'].extents.round(1).tolist(), walls=p['walls'],
            infill_pct=p['infill'], overhang_mm2=round(p['overhang'])) for p in placed]
json.dump(rep, open(os.path.join(OUT, f'plates_{KIND}{NF}.json'), 'w'), indent=1)
seen = set()
for r in rep:
    b = r['name'] if r['name'] in Q else r['name'].rsplit('_', 1)[0]
    if b not in seen: seen.add(b); print(r['plate'], b, r['extents_mm'], 'overhang mm2', r['overhang_mm2'])
print(F3, 'PETG/TPU solid volume cm3', round(sum(p['mesh'].volume for p in placed) / 1000, 1))
