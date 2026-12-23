"""VTK stills of extraHand v2 (no Blender)."""
import os, sys, math, numpy as np, vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
from assembly import *
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "renders"); os.makedirs(OUT, exist_ok=True)
GRAPHITE, SHADOW, BRASS, SAND, IVORY, STEEL, BLACK = "#3a3d44", "#1c1d21", "#d2a052", "#b9a68a", "#ece8e0", "#b9bcc2", "#1d1d20"
COL = dict(carrier=SAND, servo=BLACK, prox_n=GRAPHITE, prox_p=GRAPHITE, dist=GRAPHITE, pad_prox=IVORY, pad_dist=IVORY, coupler=BRASS, link=BRASS, frame=GRAPHITE, base=GRAPHITE,
           accent_ring=BRASS, door=GRAPHITE, palm_pad=IVORY, horn_screw=STEEL, pin=STEEL, brg=STEEL, cap=BRASS)
# palette B, after the "Perfect Leg" reference: fixed parts dark cocoa, moving parts sand, copper only on drive links and joint hardware
COCOA, TAN, COPPER = "#5a4638", "#cdae88", "#d9772c"
WARM = dict(COL, carrier=COCOA, frame=COCOA, base=COCOA, door=COCOA, prox_n=TAN, prox_p=TAN, dist=TAN, coupler=COPPER, link=COPPER, cap=COPPER, accent_ring=COPPER, pad_prox="#26231f", pad_dist="#26231f", palm_pad="#26231f")
# default palette, after the user's own design board: graphite shells, bare-metal tone only on joints and links, black ribbed pads
SHELL, METAL, RUBBER = "#33353a", "#d6d8dc", "#161618"
STUDIO = dict(COL, carrier=METAL, palm=SHELL, wrist=SHELL, pod=SHELL, collar=METAL, badge=METAL, prox_n=SHELL, prox_p=SHELL, dist=SHELL, coupler=METAL, link=METAL, cap=METAL, pad_prox=RUBBER, pad_dist=RUBBER, palm_pad=RUBBER)
CABLE, LOOPC, PCB = "#e8842c", "#3f86d6", "#1d5b46"
COL.update(dock=SHELL, dock_lid=SHELL, cable0=CABLE, cable1=CABLE, cable2=CABLE, cable3=CABLE, loop=LOOPC, pcb=PCB, conn="#e9e6dc", chip="#17181a", screwterm="#2f9e5b", switch="#101012", usb=METAL)
COL.update(WARM if os.environ.get("WARM") else STUDIO)
SUF = "_warm" if os.environ.get("WARM") else ""
def color(n): b = n.split(":")[0]; return COL.get(b) or COL.get(b.split("_")[0], GRAPHITE)
rgb = lambda h: [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)]
lin = lambda h: [c / 12.92 if c < .04045 else ((c + .055) / 1.055) ** 2.4 for c in rgb(h)]      # PBR shading works in linear light
def actor(m, col, op=1.0):
    pd = vtk.vtkPolyData(); p = vtk.vtkPoints(); p.SetData(numpy_to_vtk(np.asarray(m.vertices, float), deep=True)); f = np.hstack([np.full((len(m.faces), 1), 3), m.faces]).astype(np.int64).ravel()
    c = vtk.vtkCellArray(); c.SetCells(len(m.faces), numpy_to_vtkIdTypeArray(f, deep=True)); pd.SetPoints(p); pd.SetPolys(c)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(32); n.SplittingOn(); n.Update()
    mp = vtk.vtkPolyDataMapper(); mp.SetInputData(n.GetOutput()); a = vtk.vtkActor(); a.SetMapper(mp); q = a.GetProperty(); q.SetInterpolationToPBR() if op == 1 else None
    q.SetColor(*(lin(col) if op == 1 else rgb(col))); q.SetOpacity(op); q.SetMetallic(.55 if col in (BRASS, STEEL) else .45 if col == METAL else .0); q.SetRoughness(.34 if col in (BRASS, STEEL, METAL) else .75 if col == RUBBER else .46)
    if op < 1: q.SetAmbient(.3); q.SetDiffuse(.6); q.SetSpecular(.5)
    return a
def env():
    w, h = 256, 128; im = np.zeros((h, w, 3), np.float32); v = np.linspace(0, 1, h)[:, None]
    im[:] = (.05 + .22 * v)[..., None]
    for u0, u1, v0, v1, k in ((15, 70, 70, 118, 1.7), (140, 190, 60, 122, 1.2), (212, 236, 40, 118, 1.0)): im[v0:v1, u0:u1] = k
    d = vtk.vtkImageData(); d.SetDimensions(w, h, 1); d.GetPointData().SetScalars(numpy_to_vtk(im.reshape(-1, 3), deep=True)); t = vtk.vtkTexture(); t.SetInputData(d); t.SetColorModeToDirectScalars(); t.MipmapOn(); t.InterpolateOn(); return t
def render(name, parts, eye, look, up=(0, 0, 1), size=(1500, 1700), ang=22, glass=(), hide=(), anchors=None, colors={}):
    r = vtk.vtkRenderer(); r.GradientBackgroundOn(); r.SetBackground(*rgb("#15110e" if "warm" in SUF else "#c9cacc")); r.SetBackground2(*rgb("#3a302a" if "warm" in SUF else "#e6e6e7")); r.UseImageBasedLightingOn(); r.SetEnvironmentTexture(env()); r.SetEnvironmentUp(0, 0, 1); r.SetEnvironmentRight(1, 0, 0)
    r.SetUseDepthPeeling(1); r.SetMaximumNumberOfPeels(10); r.SetOcclusionRatio(.03)
    for n, m in parts.items():
        b = n.split(":")[0]
        if b in hide: continue
        r.AddActor(actor(m, colors.get(b) or colors.get(n) or color(n), .16 if (b in glass or n in glass) else 1.))
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.SetSize(*size); w.SetMultiSamples(8); w.AddRenderer(r)
    for p, i, c in (((1, -1.3, 1.7), 1.5, "#ffffff"), ((-1.5, -.4, .7), .6, "#dfe8ff"), ((.2, 1.5, 1), .8, "#fff3e0")):
        l = vtk.vtkLight(); l.SetLightTypeToSceneLight(); l.SetPosition(*(np.array(p) * 900)); l.SetFocalPoint(0, 0, 0); l.SetIntensity(i); l.SetColor(*rgb(c)); r.AddLight(l)
    c = r.GetActiveCamera(); c.SetPosition(*eye); c.SetFocalPoint(*look); c.SetViewUp(*up); c.SetViewAngle(ang); r.ResetCameraClippingRange(); w.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(w); g.ReadFrontBufferOff(); g.Update(); o = vtk.vtkPNGWriter(); o.SetFileName(os.path.join(OUT, name + SUF + ".png")); o.SetInputConnection(g.GetOutputPort()); o.Write(); print("wrote", name)
    res = {}
    for k, p in (anchors or {}).items():
        q = vtk.vtkCoordinate(); q.SetCoordinateSystemToWorld(); q.SetValue(*p); x, y = q.GetComputedDoubleDisplayValue(r); res[k] = [round(x / size[0], 4), round(1 - y / size[1], 4)]
    return res
NF = int(os.environ.get("NF", 4)); SUF = f"_{NF}" + SUF
def service():
    k = NF - 1; P = hand(5, NF, modules=range(k)); M = seat(NF, k)
    for n, m in finger(5, k + 1).items(): m.apply_translation((112 if n in ("pod", "badge") else 50, 0, 0)); m.apply_transform(M); P[f"{n}:9"] = m
    return P
def core(): return hand(5, NF, modules=(NF // 2,))                       # the frame with one cartridge on it
EX = dict(prox_n=-34, cap_P1n=-50, cap_P2n=-50, brg_P1n=-24, brg_P2n=-24, coupler=-15, pin_B0=-6, pin_D=-6, prox_p=44, cap_P1p=60, cap_P2p=60, brg_P1p=33, brg_P2p=33, link=20, brg_K=20, brg_C=20, horn_screw=34, pin_K=62, pin_P1=0, pin_P2=0)
def exploded():
    P = finger(0)
    for n, m in P.items():
        m.apply_translation((0, EX.get(n, 0), 0))
        if n in ("dist", "pad_dist", "pin_P2", "pin_D"): m.apply_translation((0, 0, 24))
        if n in ("pad_prox", "pad_dist"): m.apply_translation((-20, 0, 0))
        if n == "servo": m.apply_translation((0, -46, 0))
        if n == "pod": m.apply_translation((34, -84, 0))
        if n == "badge": m.apply_translation((34, -100, 0))
    return P
def board(M=np.eye(4)):                                                  # stand-in for the 42 x 33 Waveshare adapter: outline and holes are real, connector places are indicative
    bx = lambda a, b, c, d, e, f: trimesh.creation.box((b - a, d - c, f - e)).apply_translation(((a + b) / 2, (c + d) / 2, (e + f) / 2))
    P = dict(pcb=bx(-35, 7, -16.5, 16.5, 7, 8.6), usb=bx(-18, -9, 10, 17.5, 8.6, 11.8), screwterm=bx(-1.5, 7.5, -13, -2, 8.6, 18), chip=bx(-20, -13, -4, 3, 8.6, 10.2), switch=bx(29.7, 42.7, -9.6, 9.6, 14, 31.5).union(bx(28.4, 44, -10.4, 10.4, 31.6, 33.6))); P["conn:0"] = bx(-35.5, -28, 1.5, 9.5, 8.6, 15); P["conn:1"] = bx(-35.5, -28, -9.5, -1.5, 8.6, 15); P["chip:1"] = bx(-6, 6, 4, 16, 8.6, 19)
    return {n: m.apply_transform(M) for n, m in P.items()}
def dock_at(M, lift=0.):
    D = {n: trimesh.load(os.path.join(os.path.dirname(OUT), "parts", n + ".stl")).apply_translation((0, 0, lift if n == "dock_lid" else 0)).apply_transform(M) for n in ("dock", "dock_lid")}; return {**D, **board(M)}
def wiring(lift=34.):
    a = HANDS[NF]["angles"][0] + HANDS[NF]["exit"]; P = hand(5, NF); P.update(wires(NF)); M = Rz(a) @ trimesh.transformations.translation_matrix((158, 0, -70.5)); P.update(dock_at(M, lift))
    for n, y in (("cable0", 2.3), ("loop", -2.3)): q = trimesh.transform_points([(61, y, -64.5), (84, y * 1.6, -64.3), (106, y * 2.4, -58.5), (126, y * 2.4, -58.5)], Rz(a)); P[n + ":t"] = tube(q)
    return P, M
def anch(P, d): return {k: tuple(P[n].bounds.mean(0) + np.array(o)) for k, (n, o) in d.items()}
if __name__ == "__main__":
    import json
    for s in sys.argv[1:]:
        r = None
        if s == "hero": P = hand(8, NF); r = render("hero", P, (330, -420, 170), (0, 0, 12), ang=21, anchors=anch(P, dict(cap=("cap_P2p:1", (0, 0, 0)), pad=("pad_dist:1", (0, 0, 0)), pod=("pod:1", (0, 0, 0)), ring=("collar", (0, -32, 0)), palm=("palm", (0, 0, 28)), link=("link:1", (0, 0, 0)), badge=("badge:1", (0, 0, 0)))))
        if s == "core": P = core(); r = render("core", P, (330, -420, 170), (0, 0, -8), ang=19)
        if s == "side": P = hand(8, NF); r = render("side", P, (-120, -560, 40), (0, 0, 12), ang=20)
        if s == "pads": P = hand(-12, NF); r = render("pads", P, (300, -300, 330), (0, 0, 14), ang=21)
        if s == "finger": r = render("finger", finger(30), (150, 330, 120), (22, 0, 12), ang=23)
        if s == "open": r = render("open", {**hand((-10, 20, 40, 10)[:NF], NF, pods=False), **wires(NF)}, (330, -420, 150), (0, 0, 10), ang=22)
        if s == "service": P = service(); r = render("service", P, (260, -520, 210), (38, -28, 6), size=(1700, 1400), ang=26, anchors=anch(P, dict(pod=("pod:9", (0, 0, 0)), servo=("servo:9", (0, 0, 0)), carrier=("carrier:9", (0, 0, 14)), tip=("dist:9", (0, 0, 0)), wrist=("wrist", (0, -30, 0)))))
        if s == "wiring":
            P, M = wiring(); a = math.radians(HANDS[NF]["angles"][0] + HANDS[NF]["exit"]); u = np.array((math.cos(a), math.sin(a), 0)); w = np.array((-u[1], u[0], 0)); side = -1 if NF == 3 else -1; look = 74 * u + np.array((0, 0, 8)); eye = look + side * w * 560 + u * 60 + np.array((0, 0, 250))
            r = render("wiring", P, eye, look, size=(2000, 1300), ang=23, glass=("pod", "wrist", "badge", "collar", "carrier"), anchors={**anch(P, dict(cable=("cable0:t", (0, 0, 0)), lid=("dock_lid", (0, 0, 2)), pcb=("pcb", (0, 0, 2)), switch=("switch", (0, 0, 10)), ring=("cable1", (0, 0, 0)), dock=("dock", (0, 0, 0)))), **{f"servo{k}": tuple(P[f"servo:{k}"].bounds.mean(0)) for k in range(NF)}})
        if s == "under": P = hand(5, NF); P.update(wires(NF)); r = render("under", {n: m for n, m in P.items() if n.split(":")[0] not in ("collar",)}, (230, -330, -420), (0, 0, -30), ang=17, size=(1500, 1400), glass=("wrist", "pod", "badge", "carrier", "palm"))
        if s == "dock": P = dock_at(np.eye(4), 38.); r = render("dock", P, (-190, -300, 230), (0, 0, 24), size=(1500, 1100), ang=19, anchors=anch(P, dict(pcb=("pcb", (0, 0, 2)), term=("screwterm", (0, 0, 0)), switch=("switch", (0, 0, 10)), lid=("dock_lid", (0, 0, 2)), usb=("usb", (0, 0, 0)))))
        if s == "exploded": P = exploded(); r = render("exploded", P, (330, 330, 150), (22, 4, 26), size=(1700, 1500), ang=24, anchors=anch(P, {k: (k, (0, 0, 0)) for k in ("prox_n", "prox_p", "dist", "pad_dist", "coupler", "link", "carrier", "servo", "pin_K", "cap_P1p", "horn_screw", "brg_P2p")}))
        if s == "grasp":
            P = hand(3 if NF == 4 else -1, NF); b = trimesh.creation.icosphere(5, 27); b.apply_translation((0, 0, 68)); P["ball"] = b
            r = render("grasp", P, (330, -420, 150), (0, 0, 12), ang=21, colors={"ball": "#e0752d"})
        if r: json.dump(r, open(os.path.join(OUT, s + SUF + ".json"), "w"), indent=1)
