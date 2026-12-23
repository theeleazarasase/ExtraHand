"""The picture: two hands built from the real CAD. Left is the sim's own prediction, right is posed from the real servo readings.
A blue ghost on the left shows where the real fingers are whenever the two disagree."""
import os, sys, math, glob, numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); sys.dont_write_bytecode = True; import importlib.util as iu
_s = iu.spec_from_file_location("hand_cad_params", os.path.join(HERE, "..", "..", "cad", "hand", "params.py")); C = iu.module_from_spec(_s); _s.loader.exec_module(C)      # by path: sim/v2 loads another file called params
MESH = os.path.join(HERE, "..", "..", "sim", "video", "mesh"); X = .125; Z = .205; GHOST_DEG = .8
MAT = dict(shell=(".19 .20 .22 1", .45, .55), metal=(".70 .71 .74 1", .7, .7), steel=(".86 .87 .90 1", .9, .8), black=(".06 .06 .068 1", .5, .6), rubber=(".10 .10 .105 1", .1, .2), cable=(".90 .36 .06 1", .3, .4), orange=(".95 .42 .10 1", .5, .6))
def T(x, y, z): m = np.eye(4); m[:3, 3] = x, y, z; return m
def R(ax, a):
    c, s = math.cos(a), math.sin(a); m = np.eye(4); i, j = [k for k in range(3) if k != ax]; m[i, i] = m[j, j] = c; m[i, j], m[j, i] = (-s, s) if ax != 1 else (s, -s); return m
def raw(deg):
    p0, p = C.pose(0), C.pose(deg); ang = lambda a, b: math.atan2(b[1] - a[1], b[0] - a[0]); mov = lambda t, a, b: T(b[0] / 1e3, 0, b[1] / 1e3) @ R(1, -t) @ T(-a[0] / 1e3, 0, -a[1] / 1e3)
    return dict(p=mov(p["th"], C.P1, C.P1), d=mov(p["th"] + p["q"], p0["P2"], p["P2"]), c=mov(ang(p["B0"], p["D"]) - ang(p0["B0"], p0["D"]), p0["B0"], p["B0"]), l=mov(ang(p["C"], p["K"]) - ang(p0["C"], p0["K"]), p0["C"], p["C"]), h=mov(p["th"], C.O, C.O))
class Scene:
    def __init__(s, n, w=1600, h=960):
        s.n = n; names = [os.path.basename(f)[:-4] for f in sorted(glob.glob(MESH + "/*.stl"))]; use = [f for f in names if f.startswith((f"body{n}_", "finger_"))]
        geom = lambda f, x="": f'<geom type="mesh" mesh="{f}" material="{f.split("_")[-1]}" {x}/>'
        car = [T(x, 0, Z) @ R(0, math.pi) @ R(2, math.radians(45 if n == 4 else 0)) for x in (-X, X)]; s.seat = [[c @ T(C.HANDS[n]["dx"] / 1e3 * math.cos(a), C.HANDS[n]["dx"] / 1e3 * math.sin(a), 0) @ R(2, a) for a in map(math.radians, C.HANDS[n]["angles"])] for c in car]
        def fixed(m, inner): q = np.zeros(4); mujoco.mju_mat2Quat(q, m[:3, :3].ravel()); return f'<body pos="{m[0,3]} {m[1,3]} {m[2,3]}" quat="{q[0]} {q[1]} {q[2]} {q[3]}">{inner}</body>'
        b = ""
        for k in (0, 1):
            b += fixed(car[k], "".join(geom(f) for f in use if f.startswith("body")) + '<geom type="cylinder" size=".013 .2" pos="0 0 -.27" material="metal"/><geom type="cylinder" size=".024 .005" pos="0 0 -.0755" material="shell"/>')
            for i in range(n):
                b += fixed(s.seat[k][i], "".join(geom(f) for f in use if f.startswith("finger_s_") or f.startswith(f"finger_b{i}_")))
                b += "".join(f'<body name="{k}{i}{q}" mocap="true">' + "".join(geom(f) for f in use if f.startswith(f"finger_{q}_")) + "</body>" for q in "pdclh")
                if k == 0: b += "".join(f'<body name="g{i}{q}" mocap="true">' + "".join(f'<geom type="mesh" mesh="{f}" rgba=".10 .42 .95 0" group="1"/>' for f in use if f.startswith(f"finger_{q}_") and f.endswith(("shell", "rubber"))) + "</body>" for q in "pd")
            b += f'<body name="o{k}" mocap="true"><geom name="o{k}" type="sphere" size=".027" material="orange"/></body>'
        x = f'''<mujoco><visual><global offwidth="{w}" offheight="{h}" fovy="30"/><quality shadowsize="4096" offsamples="4"/><headlight ambient=".34 .35 .37" diffuse=".22 .22 .23" specular=".1 .1 .1"/><map znear=".01" shadowclip=".7" haze=".5"/><rgba haze=".89 .905 .93 1"/></visual>
          <asset>{"".join(f'<mesh name="{f}" file="{os.path.join(MESH, f)}.stl" scale=".001 .001 .001"/>' for f in use)}{"".join(f'<material name="{k}" rgba="{c}" specular="{sp}" shininess="{sh}"/>' for k, (c, sp, sh) in MAT.items())}
          <texture type="skybox" builtin="gradient" rgb1=".89 .905 .93" rgb2=".80 .83 .87" width="256" height="256"/><material name="floor" rgba=".60 .615 .64 1" specular="0" reflectance=".05"/></asset>
          <worldbody><light directional="true" pos="-.5 -.7 1.4" dir=".10 .22 -1" diffuse=".62 .62 .62" specular=".5 .5 .5"/><light directional="true" pos=".8 -.6 .7" dir="-.8 .6 -.5" diffuse=".30 .31 .34" castshadow="false"/><light directional="true" pos="0 .8 .6" dir="0 -.8 -.4" diffuse=".28 .27 .26" castshadow="false"/>
          <geom type="plane" size="0 0 .1" material="floor"/>{b}</worldbody></mujoco>'''
        s.m = mujoco.MjModel.from_xml_string(x); s.d = mujoco.MjData(s.m); s.r = mujoco.Renderer(s.m, h, w); s.cam = mujoco.MjvCamera(); s.cam.lookat[:] = 0, 0, .136; s.view()
        s.mid = lambda name: int(s.m.body_mocapid[s.m.body(name).id]); s.id = {(k, i, q): s.mid(f"{k}{i}{q}") for k in (0, 1) for i in range(n) for q in "pdclh"}; s.gid = {(i, q): s.mid(f"g{i}{q}") for i in range(n) for q in "pd"}
        s.gg = [[g for g in range(s.m.ngeom) if s.m.body(int(s.m.geom_bodyid[g])).name in (f"g{i}p", f"g{i}d")] for i in range(n)]; s.og = [s.m.geom(f"o{k}").id for k in (0, 1)]
        zero = {k: np.linalg.inv(v) for k, v in raw(0).items()}; s.D = np.arange(-26, 76.1, 1.); s.tab = {q: np.array([raw(float(d))[q] @ zero[q] for d in s.D]) for q in "pdclh"}; s.pose([0] * n, [0] * n, None, None)
    def view(s, az=0., el=0., zoom=1.): s.cam.azimuth = 90 + az; s.cam.elevation = float(np.clip(-13 + el, -80, -2)); s.cam.distance = .74 / float(np.clip(zoom, .5, 2.5))
    def put(s, j, m): s.d.mocap_pos[j] = m[:3, 3]; mujoco.mju_mat2Quat(s.d.mocap_quat[j], m[:3, :3].ravel())
    def at(s, q, deg): f = float(np.clip(deg, s.D[0], s.D[-1] - .001)) - s.D[0]; k = int(f); f -= k; return s.tab[q][k] * (1 - f) + s.tab[q][k + 1] * f
    def pose(s, sim, real, ball_sim, ball_real):
        """finger angles of both hands (deg), ball radius (m) or None in each"""
        for k, deg in enumerate((sim, real)):
            for i in range(s.n):
                for q in "pdclh": s.put(s.id[k, i, q], s.seat[k][i] @ s.at(q, deg[i]))
        for i in range(s.n):
            for q in "pd": s.put(s.gid[i, q], s.seat[0][i] @ s.at(q, real[i]))
            s.m.geom_rgba[s.gg[i], 3] = float(np.clip((abs(sim[i] - real[i]) - GHOST_DEG) / 1.2, 0, 1)) * .5
        for k, r in enumerate((ball_sim, ball_real)): s.d.mocap_pos[s.mid(f"o{k}")] = (-X, X)[k], 0, Z - .068; s.m.geom_size[s.og[k], 0] = r or .001; s.m.geom_rgba[s.og[k], 3] = 1 if r else 0; s.m.geom_matid[s.og[k]] = s.m.material("orange").id if r else -1
    def image(s): mujoco.mj_forward(s.m, s.d); s.r.update_scene(s.d, s.cam); return s.r.render()
if __name__ == "__main__":
    from PIL import Image; import time
    for n in (3, 4):
        S = Scene(n); S.pose([-12.] * n, [-1.] * n, .027, .027); Image.fromarray(S.image()).save(f"{sys.argv[1]}/scene{n}.png"); t = time.time(); [(S.pose([-12.] * n, [-1.] * n, .027, None), S.image()) for _ in range(40)]; print(n, "fingers:", round(40 / (time.time() - t)), "pictures a second")
