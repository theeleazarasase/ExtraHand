"""Blender frames of motion.json.   Blender -b -P blend.py -- still 0,200     -- range 0 240     -- anchors"""
import bpy, os, sys, json, math; from mathutils import Matrix, Vector
sys.dont_write_bytecode = True; H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(H, "..", "..", "cad", "hand")); from params import *
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
A = sys.argv[sys.argv.index("--") + 1:]; M = json.load(open(os.path.join(H, "motion.json"))); FR = {k: r["frames"] for k, r in M["hands"].items()}; NF = len(FR["3"]); DXW = {"3": -.195, "4": .195}; W, HH = 1920, 1080
sc = bpy.context.scene
for o in list(bpy.data.objects): bpy.data.objects.remove(o)
sc.render.engine = "BLENDER_EEVEE"; sc.render.resolution_x, sc.render.resolution_y = W, HH; sc.render.resolution_percentage = 100; sc.view_settings.view_transform = "AgX"
try: sc.view_settings.look = "AgX - Medium High Contrast"
except Exception: pass
for a, v in (("taa_render_samples", 16), ("use_raytracing", False), ("use_shadows", True)):
    try: setattr(sc.eevee, a, v)
    except Exception: pass
w = bpy.data.worlds.new("W"); sc.world = w; w.use_nodes = True; b = w.node_tree.nodes["Background"]; b.inputs[0].default_value = (.86, .88, .91, 1); b.inputs[1].default_value = .55
def mat(n, c, r=.45, m=0., coat=0.):
    x = bpy.data.materials.new(n); x.use_nodes = True; p = x.node_tree.nodes["Principled BSDF"]; p.inputs["Base Color"].default_value = (*c, 1); p.inputs["Roughness"].default_value = r; p.inputs["Metallic"].default_value = m; p.inputs["Coat Weight"].default_value = coat; return x
MT = dict(shell=mat("shell", (.036, .038, .044), .42, 0, .25), metal=mat("metal", (.66, .67, .69), .30, .75), steel=mat("steel", (.86, .87, .89), .2, 1), black=mat("black", (.012, .012, .014), .35, .2), rubber=mat("rubber", (.012, .012, .012), .75), cable=mat("cable", (.80, .25, .03), .5),
          floor=mat("floor", (.50, .52, .55), .6), stand=mat("stand", (.10, .105, .115), .45), ball=mat("ball", (.93, .27, .03), .38, 0, .3), cube=mat("cube", (.03, .19, .55), .38, 0, .3), can=mat("can", (.62, .03, .03), .3, 0, .5), lid=mat("lid", (.75, .76, .78), .25, 1))
def link(o, m, par=None):
    if o.name not in sc.collection.objects: sc.collection.objects.link(o)
    if m: o.data.materials.clear(); o.data.materials.append(MT[m])
    if par: o.parent = par
    return o
ME = {}
def stl(name, par):
    if name not in ME:
        bpy.ops.wm.stl_import(filepath=os.path.join(H, "mesh", name + ".stl"), global_scale=.001); o = bpy.context.object; bpy.ops.object.shade_auto_smooth(angle=math.radians(32)); ME[name] = o; o.data.materials.clear(); o.data.materials.append(MT[name.split("_")[-1]]); o.parent = par; return o
    o = ME[name].copy(); sc.collection.objects.link(o); o.parent = par; return o
def empty(n, par=None): o = bpy.data.objects.new(n, None); sc.collection.objects.link(o); o.parent = par; o.rotation_mode = "QUATERNION"; return o
def prim(kind, m, par=None, bev=0, **k):
    getattr(bpy.ops.mesh, f"primitive_{kind}_add")(**k); o = bpy.context.object; o.data.materials.append(MT[m]); o.parent = par
    if bev: q = o.modifiers.new("b", "BEVEL"); q.width = bev; q.segments = 4; q.limit_method = "ANGLE"
    bpy.ops.object.shade_auto_smooth(angle=math.radians(35)); return o
prim("plane", "floor", size=30)
def mov(t, a, b_): T = lambda x, y, z: Matrix.Translation((x * .001, y * .001, z * .001)); return T(b_[0], 0, b_[1]) @ Matrix.Rotation(-t, 4, "Y") @ T(-a[0], 0, -a[1])
def raw(deg):
    p0, p = pose(0), pose(deg); ang = lambda a, b_: math.atan2(b_[1] - a[1], b_[0] - a[0])
    return dict(p=mov(p["th"], P1, P1), d=mov(p["th"] + p["q"], p0["P2"], p["P2"]), c=mov(ang(p["B0"], p["D"]) - ang(p0["B0"], p0["D"]), p0["B0"], p["B0"]), l=mov(ang(p["C"], p["K"]) - ang(p0["C"], p0["K"]), p0["C"], p["C"]), h=mov(p["th"], O, O))
R0 = {k: v.inverted() for k, v in raw(0).items()}
FILES = os.listdir(os.path.join(H, "mesh")); CAR, FING, OB = {}, {}, {}
for k in "34":
    n = int(k); car = empty("car" + k); car.rotation_quaternion = Matrix.Rotation(math.pi, 4, "X").to_quaternion(); CAR[k] = car; hb = empty("hb" + k, car); hb.rotation_quaternion = Matrix.Rotation(math.radians(45 if k == "4" else 0), 4, "Z").to_quaternion()
    for f in FILES:
        if f.startswith("body" + k): stl(f[:-4], hb)
    prim("cylinder", "metal", car, .0008, radius=.013, depth=.7, location=(0, 0, -.0705 - .35), vertices=64); prim("cylinder", "shell", car, .001, radius=.024, depth=.010, location=(0, 0, -.0705 - .005), vertices=64)
    FING[k] = []
    for i in range(n):
        s = empty(f"seat{k}{i}", hb); s.rotation_quaternion = Matrix.Rotation(math.radians(HANDS[n]["angles"][i]), 4, "Z").to_quaternion(); a = math.radians(HANDS[n]["angles"][i]); dx = HANDS[n]["dx"] * .001; s.location = (dx * math.cos(a), dx * math.sin(a), 0); g = {q: empty(f"g{k}{i}{q}", s) for q in "pdclh"}
        for f in FILES:
            if not f.startswith("finger_"): continue
            q = f.split("_")[1]
            if q[0] == "b":
                if int(q[1]) == i: stl(f[:-4], s)
            else: stl(f[:-4], s if q == "s" else g[q])
        FING[k].append(g)
    OB[k] = {}
    for o in M["objs"]:
        e = empty(o["n"] + k); OB[k][o["n"]] = e
        if o["n"] == "ball": prim("uv_sphere", "ball", e, radius=.027, segments=96, ring_count=48)
        if o["n"] == "cube": prim("cube", "cube", e, .0018, size=.040)
        if o["n"] == "can": prim("cylinder", "can", e, .0012, radius=.025, depth=.074, vertices=96); [prim("cylinder", "lid", e, .001, radius=.0246, depth=.0032, location=(0, 0, z), vertices=96) for z in (-.0384, .0384)]
        for x in (-.085, .085):
            prim("cylinder", "stand", None, .0012, radius=.017, depth=.030, location=(DXW[k] + x, o["y"], .015), vertices=80)
            if o["n"] == "ball": prim("torus", "stand", None, major_radius=.0155, minor_radius=.0015, major_segments=80, location=(DXW[k] + x, o["y"], .033)); prim("cylinder", "stand", None, radius=.0165, depth=.003, location=(DXW[k] + x, o["y"], .0312), vertices=80)
def area(loc, tgt, size, p, c=(1, 1, 1)):
    l = bpy.data.lights.new("a", "AREA"); l.size = size; l.energy = p; l.color = c; o = bpy.data.objects.new("a", l); sc.collection.objects.link(o); o.location = loc; o.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
area((-.9, -1.1, 1.5), (0, 0, .1), 1.0, 26); area((1.3, -.7, .8), (0, 0, .15), 1.2, 12, (.92, .95, 1)); area((.3, 1.3, 1.1), (0, 0, .15), 1.0, 26, (1, .96, .9))
cd = bpy.data.cameras.new("c"); cam = bpy.data.objects.new("c", cd); sc.collection.objects.link(cam); sc.camera = cam; cd.lens = 50; cd.clip_start = .01
def setf(i):
    u = i / (NF - 1); az = math.radians(-6 + 12 * u); el = math.radians(25); r = 1.30; t = Vector((0, -.005, .112)); cam.location = t + Vector((r * math.cos(el) * math.sin(az), -r * math.cos(el) * math.cos(az), r * math.sin(el))); cam.rotation_euler = (t - cam.location).to_track_quat("-Z", "Y").to_euler()
    for k in "34":
        f = FR[k][i]; CAR[k].location = (f["car"][0] + DXW[k], f["car"][1], f["car"][2])
        for g, dg in zip(FING[k], f["deg"]):
            for q, m in raw(dg).items(): l, r_, _ = (m @ R0[q]).decompose(); g[q].location = l; g[q].rotation_quaternion = r_
        for n, e in OB[k].items(): p = f["obj"][n]; e.location = (p[0] + DXW[k], p[1], p[2]); e.rotation_quaternion = p[3:]
    bpy.context.view_layer.update()
def shot(i, path): setf(i); sc.render.filepath = path; bpy.ops.render.render(write_still=True)
if A[0] == "still":
    import time; os.makedirs(H + "/stills", exist_ok=True)
    for i in map(int, A[1].split(",")): t = time.time(); shot(i, f"{H}/stills/s_{i:04d}.png"); print("TIME", i, round(time.time() - t, 2), flush=True)
if A[0] == "range":
    os.makedirs(H + "/raw", exist_ok=True); sc.render.image_settings.color_mode = "RGB"; sc.render.image_settings.compression = 40
    for i in range(int(A[1]), min(int(A[2]), NF)):
        if not os.path.exists(f"{H}/raw/f_{i:04d}.png"): shot(i, f"{H}/raw/f_{i:04d}.png")
if A[0] == "anchors":
    R = []
    for i in range(NF):
        setf(i); d = {}
        for k in "34": 
            p = CAR[k].matrix_world @ Vector((0, 0, -.078)); v = world_to_camera_view(sc, cam, p); d[k] = [v.x * W, (1 - v.y) * HH]
            for o in M["objs"]: v = world_to_camera_view(sc, cam, Vector((DXW[k] + .085, o["y"], .0))); d[k + o["n"]] = [v.x * W, (1 - v.y) * HH]
        R.append(d)
    json.dump(R, open(H + "/anchors.json", "w"))
