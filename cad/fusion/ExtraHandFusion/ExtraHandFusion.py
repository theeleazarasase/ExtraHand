"""
extraHand — the MASTER model. Fusion is the source of truth for geometry and parameters (same pattern as the
arm's ArmV1Fusion.py).

Run: Fusion > Utilities > Add-Ins > Scripts and Add-Ins > + (add this folder) > ExtraHandFusion > Run
     (in an empty design, or the hand's design).
Each run:
  1. adds missing User Parameters from extrahand_defaults.json (Modify > Change Parameters); edited values are
     never overwritten
  2. rebuilds the components from the CURRENT parameter values, using the shared feature list in
     extrahand_geometry.py: palm (12-station ring, clamp lugs, dowel bosses, coupler windows), ISO 9409-1-50 mount,
     per finger station: base (swivel shaft + sector gear), proximal, distal; and ALL FOUR actuation cartridges
     (A6, A4, A3, A1) on the shared interface, plus the swivel zero clips (tool). Only the cartridge named in
     extrahand_defaults.json ("cartridge") is shown; the others and the clips are built but hidden, so swapping
     in Fusion is a light-bulb toggle. Station components are built once and placed at each finger angle.
  3. adds revolute joints swivel / prox / dist for every finger, with limits from the parameters
  4. exports the truth for the Python side -> cad/out/fusion/: params.json, one STL per body (hand frame, home
     pose), extrahand.step
  5. asks whether to save to the Fusion project "extraHand"
Every feature is a named timeline step; diameters, lengths and offsets are live parameter expressions.
"""
import adsk.core, adsk.fusion, traceback, json, os, sys, math, importlib

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import extrahand_geometry as geo
importlib.reload(geo)                                   # Fusion keeps modules loaded between runs

PROJECT, TAG = "extraHand", "extrahand"
EXPORT = os.path.normpath(os.path.join(HERE, "..", "..", "out", "fusion"))
LOG = os.path.join(HERE, "last_run.log")
app = ui = design = root = None
SIGN = {"x": 1.0, "y": 1.0, "z": 1.0}
KINDS = []                                              # (component name, kind, part, body)
CART = {}                                               # component name -> cartridge (None = hand, "tool")

def log(msg):
    with open(LOG, "a", encoding="utf-8") as f: f.write(msg + "\n")

# ─────────────────────────────── parameters ───────────────────────────────
def setup_parameters():
    cfg = json.load(open(os.path.join(HERE, "extrahand_defaults.json"), encoding="utf-8"))
    ups = design.userParameters
    for p in cfg["parameters"]:
        if ups.itemByName(p["name"]) is None:
            ups.add(p["name"], adsk.core.ValueInput.createByString(p["expression"]), p["unit"], p["comment"])
    return cfg

def P(name):
    p = design.userParameters.itemByName(name)
    if p.unit == "mm": return p.value * 10.0               # Fusion stores lengths in cm
    if p.unit == "deg": return math.degrees(p.value)       # ... and angles in rad
    return p.value

def V(expr): return adsk.core.ValueInput.createByString(expr)
def ev(expr): return design.unitsManager.evaluateExpression(expr, "mm") * 10.0
def ex(x): return x if isinstance(x, str) else f"{x:.4f} mm"
def pt(x, y, z): return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)

# ─────────────────────────────── primitives (as ArmV1Fusion) ───────────────────────────────
def base_plane(comp, axis):
    return {"z": comp.xYConstructionPlane, "y": comp.xZConstructionPlane, "x": comp.yZConstructionPlane}[axis]

def plane(comp, axis, offset_expr, name):
    pin = comp.constructionPlanes.createInput()
    pin.setByOffset(base_plane(comp, axis), V(offset_expr if SIGN[axis] > 0 else f"-1 * ({offset_expr})"))
    pl = comp.constructionPlanes.add(pin); pl.name = name; pl.isLightBulbOn = False
    return pl

def _sp(sk, x, y, z): return sk.modelToSketchSpace(pt(x, y, z))
def _p3(axis, c, a): return {"z": (c[0], c[1], a), "y": (c[0], a, c[1]), "x": (a, c[0], c[1])}[axis]

def _ops():
    return {"new": adsk.fusion.FeatureOperations.NewBodyFeatureOperation, "join": adsk.fusion.FeatureOperations.JoinFeatureOperation,
            "cut": adsk.fusion.FeatureOperations.CutFeatureOperation}

def extrude(comp, prof, axis, len_expr, op, body, name):
    ext = comp.features.extrudeFeatures
    ei = ext.createInput(prof, _ops()[op])
    d = adsk.fusion.ExtentDirections.PositiveExtentDirection if SIGN[axis] > 0 else adsk.fusion.ExtentDirections.NegativeExtentDirection
    ei.setOneSideExtent(adsk.fusion.DistanceExtentDefinition.create(V(len_expr)), d)
    if op != "new" and body is not None: ei.participantBodies = [body]
    f = ext.add(ei); f.name = name
    if op == "new": b = f.bodies.item(0); b.name = name; return b
    return body

def cyl(comp, name, axis, c, d_expr, a0_expr, len_expr, op="new", body=None):
    d_expr, a0_expr, len_expr = ex(d_expr), ex(a0_expr), ex(len_expr)
    if op == "cut" and ev(d_expr) < 0.1: log(f"skip {name}: zero diameter"); return body
    sk = comp.sketches.add(plane(comp, axis, a0_expr, f"{name} > plane")); sk.name = name
    p3 = _p3(axis, c, ev(a0_expr)); d = ev(d_expr)
    circ = sk.sketchCurves.sketchCircles.addByCenterRadius(_sp(sk, *p3), d / 20.0)
    circ.centerSketchPoint.isFixed = True
    off = {"z": (d, d, 0), "y": (d, 0, d), "x": (0, d, d)}[axis]
    sk.sketchDimensions.addDiameterDimension(circ, _sp(sk, p3[0] + off[0], p3[1] + off[1], p3[2] + off[2])).parameter.expression = d_expr
    return extrude(comp, sk.profiles.item(0), axis, len_expr, op, body, name)

def prism(comp, name, pts, z0, z1, op="new", body=None, axis="z"):
    """Closed polygon (station or hand frame, mm) on a z plane (pts (x, y)) or a y plane (pts (x, z)), extruded from
    z0 to z1 along that axis."""
    z0, z1 = ev(ex(z0)), ev(ex(z1))
    sk = comp.sketches.add(plane(comp, axis, f"{z0:.4f} mm", f"{name} > plane")); sk.name = name
    lines = sk.sketchCurves.sketchLines
    q = [_sp(sk, *_p3(axis, (u, v), z0)) for u, v in pts]
    first = prev = lines.addByTwoPoints(q[0], q[1])
    for k in range(2, len(q)): prev = lines.addByTwoPoints(prev.endSketchPoint, q[k])
    lines.addByTwoPoints(prev.endSketchPoint, first.startSketchPoint)
    return extrude(comp, sk.profiles.item(0), axis, f"{z1 - z0:.4f} mm", op, body, name)

def combine(comp, target, tools, name):
    col = adsk.core.ObjectCollection.create()
    for t in tools: col.add(t)
    ci = comp.features.combineFeatures.createInput(target, col)
    ci.operation = _ops()["join"]; ci.isKeepToolBodies = False
    comp.features.combineFeatures.add(ci).name = name
    return target

# ─────────────────────────────── finishes + export tags ───────────────────────────────
FIN = {"structure": (0.90, 0.90, 0.88), "pad": (0.16, 0.30, 0.70), "gear": (0.80, 0.62, 0.25), "spool": (0.85, 0.45, 0.15),
       "module": (0.18, 0.18, 0.20), "tendon": (0.95, 0.15, 0.15)}

def tag(comp, kind, part, body):
    KINDS.append((comp.name, kind, part, body))
    try:
        name = f"{TAG} {kind}"; a = design.appearances.itemByName(name)
        if a is None:
            lib = app.materialLibraries.itemByName("Fusion Appearance Library") or app.materialLibraries.itemByName("Fusion 360 Appearance Library")
            a = design.appearances.addByCopy(lib.appearances.itemByName("Plastic - Matte (Yellow)"), name)
            for i in range(a.appearanceProperties.count):
                prop = a.appearanceProperties.item(i)
                if isinstance(prop, adsk.core.ColorProperty) and prop.name in ("Color", "Colour"):
                    prop.value = adsk.core.Color.create(*[int(255 * v) for v in FIN[kind]], 255)
        body.appearance = a
    except Exception:
        pass
    return body

class FusionBackend:
    """The G interface of extrahand_geometry.py, on Fusion features."""
    def __init__(self, angles): self.angles = angles
    def P(self, name): return P(name)
    def cyl(self, comp, *a, **k): return cyl(comp, *a, **k)
    def prism(self, comp, *a, **k): return prism(comp, *a, **k)
    def join(self, comp, target, tools, name): return combine(comp, target, tools, name)
    def tag(self, comp, kind, part, body): return tag(comp, kind, part, body)

# ─────────────────────────────── placement, joints, exports, project ───────────────────────────────
def station_matrix(ang_deg):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(ang_deg), adsk.core.Vector3D.create(0, 0, 1), adsk.core.Point3D.create(0, 0, 0))
    a = math.radians(ang_deg); r = P("BASE_R") / 10.0
    m.translation = adsk.core.Vector3D.create(r * math.cos(a), r * math.sin(a), 0)
    return m

def add_joints(occ, angles):
    """Revolute joints per finger: origin + axis as a sketch line in the CHILD component (station frame), so the
    joint axis follows each finger's rotation. Joints are a convenience: a failure is logged, the export still runs."""
    for k in range(len(angles)):
        for name, child, parent, axis, z_expr, (lo, hi) in geo.JOINTS:
            try:
                co, po = occ[f"{child}{k}"], occ[parent if parent == "palm" else f"{parent}{k}"]
                comp = co.component; z = ev(z_expr)
                sk = comp.sketches.add(comp.xYConstructionPlane); sk.name = f"{name} axis"; sk.isVisible = False
                d = {"z": (0, 0, 10), "y": (0, 10, 0)}[axis]
                ln = sk.sketchCurves.sketchLines.addByTwoPoints(_sp(sk, 0, 0, z), _sp(sk, d[0], d[1], z + d[2]))
                g = adsk.fusion.JointGeometry.createByPoint(ln.startSketchPoint.createForAssemblyContext(co))
                ji = root.asBuiltJoints.createInput(co, po, g)
                ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.CustomJointDirection, ln.createForAssemblyContext(co))
                jt = root.asBuiltJoints.add(ji); jt.name = f"{name}{k}"
                lim = jt.jointMotion.rotationLimits
                lim.isMinimumValueEnabled = True; lim.minimumValue = math.radians(ev_deg(lo))
                lim.isMaximumValueEnabled = True; lim.maximumValue = math.radians(ev_deg(hi))
            except Exception as e:
                log(f"joint {name}{k} not added: {e}")

def ev_deg(expr): return math.degrees(design.unitsManager.evaluateExpression(expr, "deg"))

STL_MODE = []
def stl_export(em, body, path):
    def a():
        o = em.createSTLExportOptions(body, path); o.isBinaryFormat = True
        o.unitType = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh; return o
    def b():
        o = em.createSTLExportOptions(body, path); o.isBinaryFormat = True
        o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh; return o
    def c(): return em.createSTLExportOptions(body, path)
    modes = {"full": a, "no-units": b, "defaults": c}
    for m in STL_MODE + [m for m in modes if m not in STL_MODE]:
        try:
            if os.path.exists(path): os.remove(path)
            em.execute(modes[m]())
            if os.path.exists(path) and os.path.getsize(path) > 84:
                if STL_MODE != [m]: STL_MODE[:] = [m]; log(f"  STL export mode: {m}")
                return True
        except Exception as e:
            log(f"  STL mode {m} failed: {e}")
    return False

def export_truth(occ):
    """One STL per body per placed instance (hand frame, home pose) + params.json + STEP."""
    os.makedirs(EXPORT, exist_ok=True)
    for f in os.listdir(EXPORT):
        if f.endswith(".stl"): os.remove(os.path.join(EXPORT, f))
    params = {}
    for k in range(design.userParameters.count):
        p = design.userParameters.item(k)
        params[p.name] = dict(value=P(p.name), unit=p.unit, expression=p.expression)
    em = design.exportManager; parts = []
    for inst, o in occ.items():
        for cname, kind, part, body in KINDS:
            if cname != o.component.name: continue
            fn = f"{inst}__{kind}__{part}.stl"
            if not stl_export(em, body.createForAssemblyContext(o), os.path.join(EXPORT, fn)):
                log(f"  EXPORT FAILED {fn}"); continue
            parts.append(dict(instance=inst, cartridge=CART.get(cname), kind=kind, part=part, file=fn, volume_cm3=round(float(body.volume), 3)))
    json.dump(dict(source="Fusion > ExtraHandFusion.py", units="mm", frame="hand frame (palm face z = 0, +z palm normal), home pose",
                   cartridge=SHOWN, cartridges=list(geo.CARTRIDGES + geo.LINKAGE_CARTRIDGES), finger_angles_deg=list(ANGLES), parameters=params, parts=parts),
              open(os.path.join(EXPORT, "params.json"), "w", encoding="utf-8"), indent=1)
    em.execute(em.createSTEPExportOptions(os.path.join(EXPORT, f"{TAG}.step"), root))
    log(f"exported {len(parts)} STL + params.json + {TAG}.step -> {EXPORT}")

def save_to_project(occ):
    projects = app.data.dataProjects
    proj = next((projects.item(i) for i in range(projects.count) if projects.item(i).name == PROJECT), None)
    if proj is None: proj = projects.add(PROJECT); log(f"created project {PROJECT}")
    rootf = proj.rootFolder; doc = app.activeDocument
    if doc.isSaved and doc.dataFile is not None: doc.save(f"{TAG} rebuilt by ExtraHandFusion.py")
    else: doc.saveAs(TAG, rootf, "extraHand master model (Fusion is the source of truth)", "")
    log(f"saved assembly to {PROJECT}")

def measure_plane_signs(comp):
    for axis in ("z", "y", "x"):
        SIGN[axis] = 1.0
        b = cyl(comp, f"probe {axis}", axis, (0, 0), "10 mm", "10 mm", "10 mm")
        bb = b.boundingBox; lo = {"x": bb.minPoint.x, "y": bb.minPoint.y, "z": bb.minPoint.z}[axis] * 10
        SIGN[axis] = 1.0 if lo > 5 else -1.0

ANGLES = (); SHOWN = "A6"
def run(context):
    global app, ui, design, root, ANGLES, SHOWN
    try:
        open(LOG, "w", encoding="utf-8").write("ExtraHandFusion run\n"); KINDS.clear(); CART.clear()
        app = adsk.core.Application.get(); ui = app.userInterface
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None or (design.rootComponent.occurrences.count and not any(o.component.name.startswith(TAG) for o in design.rootComponent.occurrences)):
            app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType); design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent
        cfg = setup_parameters(); ANGLES = tuple(cfg["finger_angles_deg"]); SHOWN = cfg.get("cartridge", "A6")
        for k in range(root.asBuiltJoints.count - 1, -1, -1):
            if root.asBuiltJoints.item(k).name.rstrip("0123456789") in ("swivel", "prox", "dist"): root.asBuiltJoints.item(k).deleteMe()
        for k in range(root.occurrences.count - 1, -1, -1):
            if root.occurrences.item(k).component.name.startswith(TAG): root.occurrences.item(k).deleteMe()
        probe = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); probe.component.name = f"{TAG} probe"
        measure_plane_signs(probe.component); probe.deleteMe(); log(f"plane signs: {SIGN}")

        G = FusionBackend(ANGLES); occ = {}
        shown = cfg.get("cartridge", "A6")
        linkage = shown in geo.LINKAGE_CARTRIDGES
        for name, frame, fn, cart in geo.components():
            # build every component at identity (sketch space = component space), then place station copies
            o = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()); comp = o.component; comp.name = f"{TAG} {name}"
            fn(G, comp)
            for k in range(comp.sketches.count): comp.sketches.item(k).isVisible = False
            CART[comp.name] = cart
            if frame == "hand":
                occ[name] = o
            elif frame.startswith("station:"):                             # one finger only (per-finger geometry)
                occ[name] = root.occurrences.addExistingComponent(comp, station_matrix(ANGLES[int(frame.split(":")[1])]))
                o.deleteMe()
            else:
                for k, a in enumerate(ANGLES):
                    occ[geo.inst_name(name, k)] = root.occurrences.addExistingComponent(comp, station_matrix(a))
                o.deleteMe()                                               # the build copy; the component stays referenced
            visible = cart in (None, shown) or (linkage and cart == "fingerL")
            if linkage and name in ("base", "prox", "dist"):
                visible = False
            for oc in occ.values():
                if oc.component.name == comp.name and not visible:
                    try: oc.isLightBulbOn = False
                    except Exception: pass
            log(f"built {name} ({frame}): {comp.bRepBodies.count} bodies: " + ", ".join(comp.bRepBodies.item(k).name for k in range(comp.bRepBodies.count)))
        add_joints(occ, ANGLES); log("joints added")
        export_truth(occ)
        try:
            cam = app.activeViewport.camera
            cam.target = pt(0, 0, -20); cam.eye = pt(260, -320, 200); cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
            cam.isFitView = True; app.activeViewport.camera = cam
        except Exception:
            pass
        r = ui.messageBox(f"extraHand built: {len(occ)} occurrences, {len(KINDS)} bodies per set, joints swivel/prox/dist x {len(ANGLES)}.\n"
                          f"Cartridge shown: {SHOWN} (toggle component visibility to swap).\nExported to cad/out/fusion/.\n\nSave to Fusion project “{PROJECT}”?",
                          "extraHand", adsk.core.MessageBoxButtonTypes.YesNoButtonType, adsk.core.MessageBoxIconTypes.QuestionIconType)
        if r == adsk.core.DialogResults.DialogYes: save_to_project(occ)
        log("DONE")
    except Exception:
        log("FAILED\n" + traceback.format_exc())
        if ui: ui.messageBox("extraHand build failed:\n" + traceback.format_exc())
