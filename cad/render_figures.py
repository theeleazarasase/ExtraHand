"""
Figures for documents (brief, slides) from the offline build of the CAD feature list.
  ../.venv/bin/python render_figures.py   -> figures/cad_overview.png, out/preview/parts.json (per-part volume + mass)
Panels: (a) palm-down grasp of the 54 mm ball (the sim's grasp posture), (b) the A6 cartridge with the shell hidden, labelled.
"""
import os, json, math
import numpy as np, trimesh, mujoco
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import preview as pv

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "figures"); os.makedirs(FIG, exist_ok=True)
COL = {"structure": ".90 .90 .88 1", "pad": ".16 .30 .70 1", "gear": ".85 .65 .25 1", "spool": ".88 .45 .15 1",
       "module": ".20 .20 .23 1", "tendon": ".95 .10 .10 1", "object": ".97 .55 .12 1"}
W = H = 1100; FOVY = 20.0

def scene(parts, cam, d):
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d): os.remove(os.path.join(d, f))
    assets, geoms = [], []
    for n, (inst, kind, part, m) in enumerate(parts):
        mm = m.copy(); mm.apply_scale(0.001); mm.export(os.path.join(d, f"m{n}.stl"))
        assets.append(f'<mesh name="m{n}" file="m{n}.stl"/>'); geoms.append(f'<geom type="mesh" mesh="m{n}" rgba="{COL[kind]}"/>')
    xml = f'''<mujoco><compiler meshdir="{d}"/><visual><global offwidth="{W}" offheight="{H}" fovy="{FOVY}"/><quality shadowsize="0"/></visual>
      <asset><texture name="sky" type="skybox" builtin="gradient" rgb1="1 1 1" rgb2=".86 .88 .92" width="64" height="64"/>{"".join(assets)}</asset>
      <worldbody><light pos=".4 -.4 .8" dir="-.5 .5 -1" diffuse=".75 .75 .75" castshadow="false"/>
      <light pos="-.4 .3 -.5" dir=".5 -.3 1" diffuse=".45 .45 .45" castshadow="false"/>{"".join(geoms)}</worldbody></mujoco>'''
    m = mujoco.MjModel.from_xml_string(xml); dd = mujoco.MjData(m); mujoco.mj_forward(m, dd)
    R = mujoco.Renderer(m, H, W); c = mujoco.MjvCamera(); c.lookat[:], c.distance, c.azimuth, c.elevation = cam
    R.update_scene(dd, c); img = R.render(); R.close(); return img

def project(p_mm, cam):
    """Hand-frame point (mm) -> image pixel for a MuJoCo free camera (lookat m, distance m, azimuth, elevation deg)."""
    look, dist, az, el = np.array(cam[0]), cam[1], math.radians(cam[2]), math.radians(cam[3])
    f = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    pos = look - dist * f; r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f)
    q = np.array(p_mm) / 1000 - pos; s = (H / 2) / math.tan(math.radians(FOVY) / 2)
    return W / 2 + s * (q @ r) / (q @ f), H / 2 - s * (q @ u) / (q @ f)

if __name__ == "__main__":
    G, frames, p = pv.build()
    # per-part volumes and masses (one instance each) for the BOM
    home = pv.place(G, frames, p); parts = {}
    for inst, kind, part, m in home:
        e = parts.setdefault(part, dict(kind=kind, qty=0, volume_cm3=round(abs(m.volume) / 1000, 2)))
        e["qty"] += 1
    for e in parts.values():
        e["mass_g_each"] = round(e["volume_cm3"] * pv.DENS.get(e["kind"], 0), 1) if e["kind"] != "module" else pv.SERVO_G
    json.dump(parts, open(os.path.join(pv.OUT, "parts.json"), "w"), indent=1)

    # (a) palm-down grasp of the 54 mm ball
    flip = trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0])
    grasp = pv.place(G, frames, p, (0.0, 0.05, 0.7))
    ball = trimesh.creation.icosphere(subdivisions=4, radius=27.0); ball.apply_translation([0, 0, p["PIN_H"] + p["L_PROX"] - 8])
    A = [(i, k, pt, m.copy()) for i, k, pt, m in grasp] + [("ball", "object", "ball", ball)]
    for *_, m in A: m.apply_transform(flip)
    camA = ((0, 0, 0.008), 0.80, 120, -12)
    imA = scene(A, camA, os.path.join(pv.OUT, "fig_a"))

    # (b) A6 cartridge, shell hidden, labelled
    B = [x for x in home if x[2] != "palm"]
    camB = ((0, 0, -0.035), 0.60, -62, 14)
    imB = scene(B, camB, os.path.join(pv.OUT, "fig_b"))
    a = math.radians(90)                                       # label the station at 90 deg (front-ish in this view)
    st = lambda x, y, z: (x * math.cos(a) - y * math.sin(a) + p["BASE_R"] * math.cos(a), x * math.sin(a) + y * math.cos(a) + p["BASE_R"] * math.sin(a), z)
    L = dict(xh=p["R_HORN"] - p["BASE_R"], zm=p["Z_P_TOP"] + p["SPOOL_W"] / 2)
    labels = [("finger: 45 + 35 mm links,\nsilicone pads, one tendon", st(0, 0, 28), (0.80, 0.86)),
              ("sector gear on the\nswivel shaft (m0.5)", st(0, 0, -8.5), (0.86, 0.52)),
              ("swivel servo + pinion\n(tier S, 3 x XL330)", st(L["xh"], 0, -30), (0.03, 0.58)),
              ("spool + idler: tendon\nturns to the spool", st(L["xh"], 5, L["zm"]), (0.03, 0.42)),
              ("flexion servo\n(tier P, 3 x XL330)", st(L["xh"], 5, -78), (0.03, 0.26)),
              ("cartridge frame\n(swappable, A6 shown)", (36, -10, -60), (0.86, 0.32)),
              ("ISO 9409-1-50 mount\n(arm tool flange)", (0, -30, -104), (0.86, 0.12))]

    fig, axs = plt.subplots(1, 2, figsize=(12, 6.2), dpi=170)
    axs[0].imshow(imA); axs[0].set_title("(a) palm-down grasp of a 54 mm ball", fontsize=11)
    axs[1].imshow(imB); axs[1].set_title("(b) inside: A6 cartridge (palm shell hidden)", fontsize=11)
    for txt, p3, (fx, fy) in labels:
        u, v = project(p3, camB)
        axs[1].annotate(txt, xy=(u, v), xytext=(fx * W, (1 - fy) * H), fontsize=7.5, ha="left" if fx < 0.5 else "left",
                        va="center", arrowprops=dict(arrowstyle="-", color="0.25", lw=0.7), color="0.1")
    for ax in axs: ax.axis("off")
    plt.tight_layout(); out = os.path.join(FIG, "cad_overview.png"); plt.savefig(out, bbox_inches="tight"); print("wrote", out)
    for k, e in sorted(parts.items()): print(f"{k:18} {e['kind']:9} x{e['qty']}  {e['volume_cm3']:7.2f} cm3  {e['mass_g_each']:6.1f} g each")
