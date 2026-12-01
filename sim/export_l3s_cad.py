"""
Export the L3S CAD (palm, cage, servos, cranks, pushers and the three linkage fingers) as meshes for the MuJoCo
model, each in the frame of the body that carries it, plus the drive-train kinematics as polynomials of the
proximal angle. Run once after a CAD change (needs the cad/ package: preview.py, linkfinger.py,
fusion/ExtraHandFusion/extrahand_cartridge_L3S.py):

  python export_l3s_cad.py [path/to/cad]   -> assets/l3s/*.stl, assets/l3s/l3s_cad.json

Frames (mm, as the CAD):
  palm     palm frame: palm face at z = 0, fingers along +z, finger k at angle G.angles[k] on radius BASE_R
  station  one finger's base frame: T_station(angle, BASE_R); +x radial, flexion about -y curls toward -x
  prox     origin at the proximal pin P1 = (0, 0, H) of the station frame, axes as the station at q = 0
  dist     origin at the distal pin P2 = (0, 0, H + LP)
  coupler  origin at B0 (base pivot);  slider origin at its home position;  drivelink origin at S (slider pin)
  crank    origin on the crank axis (x) at the servo level
Moving drive parts follow the proximal angle q through fitted polynomials (rad or m), checked against the CAD.
"""
import os, sys, json, math
import numpy as np, trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "cad"))
sys.path[:0] = [CAD, os.path.join(CAD, "fusion", "ExtraHandFusion")]
import preview as pv, linkfinger as F                      # noqa: E402
from linkfinger import lf                                   # noqa: E402
import extrahand_cartridge_L3S as drive                     # noqa: E402

OUT = os.path.join(HERE, "assets", "l3s"); os.makedirs(OUT, exist_ok=True)
for f in os.listdir(OUT): os.remove(os.path.join(OUT, f))
G, frames, p = pv.build()
LF, H, LP = lf.LF, lf.LF["H"], lf.LF["LP"]
k0 = lf.kin(0.0)
TH = np.radians(np.arange(-10, 90.01, 0.5))
ang = lambda v: math.atan2(v[1], v[0])                      # (x, z) direction angle


def save(name, mesh, shift=(0, 0, 0)):
    m = mesh.copy(); m.apply_translation(-np.asarray(shift, float)); m.export(os.path.join(OUT, f"{name}.stl"))
    return dict(file=f"{name}.stl", volume_mm3=float(abs(m.volume)), watertight=bool(m.is_watertight))


def fit(y):
    c = np.polynomial.polynomial.polyfit(TH, y, 4)
    return [float(v) for v in c], float(np.abs(np.polynomial.polynomial.polyval(TH, c) - y).max())


meta = dict(H=H, LP=LP, LD=LF["LD"], BASE_R=float(p["BASE_R"]), angles=[float(a) for a in G.angles],
            levels=[float(z) for z in drive.LEVELS], parts={}, poly={}, poly_err={}, origins={})
# palm-frame parts
for comp in ("palm", "mount", "cage_L3S"):
    for kind, part, b in G.tags[comp]: meta["parts"][comp] = save(comp, b.mesh)
# fixed drive parts of each station, baked into the palm frame (servo, keeper); moving ones in their own frame
for k, (a, level) in enumerate(zip(G.angles, drive.LEVELS)):
    T = pv.T_station(a, p["BASE_R"]); fixed = []
    for kind, part, b in G.tags[f"drive_L3S_{k}"]:
        if part == "crank_L3S": meta["parts"][f"crank_{k}"] = save(f"crank_{k}", b.mesh, (0, 0, level)); continue
        if part == "pusher_L3S": meta["parts"][f"pusher_{k}"] = save(f"pusher_{k}", b.mesh); continue
        m = b.mesh.copy(); m.apply_transform(T); fixed.append(m)
    meta["parts"][f"drive_fixed_{k}"] = save(f"drive_fixed_{k}", trimesh.util.concatenate(fixed))
# finger parts at the home pose (station frame), shifted to their body origins
home = {part: m for _, _, part, m in F.pose(G, 0.0)}
origin = dict(base_L=(0, 0, 0), swivel_gear=(0, 0, 0), prox_L=(0, 0, H), prox_pad_L=(0, 0, H), dist_L=(0, 0, H + LP),
              dist_pad_L=(0, 0, H + LP), coupler_L=(k0["B0"][0], 0, k0["B0"][1]), slider_L=(0, 0, 0), steel_rod_L=(0, 0, 0),
              drivelink_L=(k0["S"][0], 0, k0["S"][1]))
for part, m in home.items():
    meta["parts"][part] = save(part, m, origin[part]); meta["origins"][part] = [float(v) for v in origin[part]]
# drive-train kinematics vs proximal angle
K = [lf.kin(t) for t in TH]; s0 = k0["S"][1]
series = dict(
    dist=np.array([k["q2"] for k in K]),                                                     # rad
    coupler=np.unwrap([ang(np.subtract(k["D"], k["B0"])) for k in K]) - ang(np.subtract(k0["D"], k0["B0"])),
    slider=np.array([(k["S"][1] - s0) / 1000 for k in K]),                                   # m along +z
    drivelink=np.unwrap([ang(np.subtract(k["K"], k["S"])) for k in K]) - ang(np.subtract(k0["K"], k0["S"])),
    crank=np.array([drive.phi_of(k["S"][1] - s0) - drive.phi_of(0) for k in K]),             # rad about +x
)
for n, y in series.items(): meta["poly"][n], meta["poly_err"][n] = fit(y)
# check points for the MuJoCo model: (q, D, K, S) in the station frame, mm
meta["check"] = [dict(q=float(t), D=list(map(float, lf.kin(t)["D"])), K=list(map(float, lf.kin(t)["K"])),
                      S=list(map(float, lf.kin(t)["S"]))) for t in np.radians([-10, 0, 30, 60, 90])]
meta["B0"], meta["D0"], meta["K0"], meta["S0"] = (list(map(float, k0[n])) for n in ("B0", "D", "K", "S"))
json.dump(meta, open(os.path.join(OUT, "l3s_cad.json"), "w"), indent=1)
print(f"wrote {len(os.listdir(OUT)) - 1} meshes and l3s_cad.json to {os.path.relpath(OUT, HERE)}")
for n, e in meta["poly_err"].items(): print(f"  fit {n:9s} max error {e:.2e} {'m' if n == 'slider' else 'rad'}")
