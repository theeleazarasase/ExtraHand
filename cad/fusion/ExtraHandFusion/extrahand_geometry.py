"""
extraHand geometry, written ONCE against a small backend interface G, so the same feature list builds
  - the Fusion master model   (ExtraHandFusion.py: named timeline features, live parameter expressions), and
  - an offline preview        (cad/preview.py: trimesh + manifold, for renders and interference checks).

Backend G provides:
  G.P(name)                                   parameter value (mm, deg or unitless)
  G.cyl(comp, name, axis, c, d, a0, ln, op="new", body=None)
        cylinder along x / y / z; c = in-plane centre ((y, z) for x, (x, z) for y, (x, y) for z); d, a0, ln are
        mm numbers or Fusion expressions ("PIN_D + 0.2 mm"); op "new" | "join" | "cut" (join / cut act on body)
  G.prism(comp, name, pts, z0, z1, op="new", body=None, axis="z")
        convex polygon extruded z0 -> z1 (mm) along z (pts (x, y)), y (pts (x, z)) or x (pts (y, z))
  G.join(comp, target, tools, name)           boolean union of tool bodies into target
  G.tag(comp, kind, part, body)               finish + export tag; kind: structure | pad | gear | spool | module | tendon
  G.angles                                    finger angles (deg) of the layout being built

Frames (see cad/hand_params.py): hand-frame components (palm, cages, mount) and station-frame components
(base, prox, dist, drives) that the backend places at each finger angle. Kinematics = sim/extrahand.py.

Cartridges. Every component belongs to the hand (cartridge None), to one actuation cartridge (A6 / A4 / A3 / A1),
or to the tools ("tool": the swivel zero clip), or to the linkage finger variant ("fingerL",
extrahand_linkfinger.py: a coupled four-bar finger driven by a push rod; built hidden, checked by cad/linkfinger.py). All four cartridges are built on the same frame (_frame /
_frame_finish), so they share the interface with the palm:
  - floor clamped between the mount and 3 palm lugs by 3 M3 screws from below at IF_R, finger angle + 60, into
    M3 nuts slid into the lugs
  - interface plate located by 2 printed palm pegs; notches let the lugs pass when the palm is lowered on
  - one tendon coupler per finger on the swivel axis at Z_CPL, below a Ø6 passage in the interface plate
  - the swivel engagement point: each sector gear's pitch point on the inward ray (r = BASE_R - 7.5 mm), in
    the gear layer. A6 puts a pinion there, A4 the ring gear, A3 and A1 a toothed lock key.
"""
import math, importlib
import extrahand_linkfinger as lf
import extrahand_cartridge_L3 as l3
import extrahand_cartridge_L3S as l3s
importlib.reload(lf); importlib.reload(l3); importlib.reload(l3s)             # Fusion keeps modules loaded between runs

CARTRIDGES = ("A6", "A4", "A3", "A1")
LINKAGE_CARTRIDGES = ("L3", "L3S")

# ── component list: (name, frame, builder, cartridge); "station" components are instanced at every finger angle ──
def components():
    return [("palm", "hand", build_palm, None), ("mount", "hand", build_mount, None),
            ("base", "station", build_base, None), ("prox", "station", build_prox, None), ("dist", "station", build_dist, None),
            ("cage_A6", "hand", build_cage_a6, "A6"), ("drive_A6", "station", build_drive_a6, "A6"),
            ("cage_A4", "hand", build_cage_a4, "A4"), ("ring_A4", "hand", build_ring_a4, "A4"),
            ("drive_A4", "station", build_drive_flex, "A4"),
            ("cage_A3", "hand", build_cage_a3, "A3"), ("drive_A3", "station", build_drive_flex, "A3"),
            ("cage_A1", "hand", build_cage_a1, "A1"), ("whiffle_A1", "hand", build_whiffle_a1, "A1"),
            ("drive_A1", "station", build_drive_a1, "A1"),
            ("zero_clip", "station", build_zero_clip, "tool")] + \
           [(name, "station", fn, "fingerL") for name, fn in lf.COMPONENTS] + \
           l3.components() + l3s.components()

LOCKED = ("A3", "A1")          # cartridges whose swivels are keyed at 0

def inst_name(comp, k):
    """Instance name of a station component at finger k (drive_A6 -> drive_A6_0; base -> base0)."""
    return f"{comp}_{k}" if comp[-1].isdigit() else f"{comp}{k}"

# joints (child, parent, axis in the station frame, origin z expression, range parameter names)
JOINTS = [("swivel", "base", "palm", "z", "0 mm", ("-SWIVEL_RANGE", "SWIVEL_RANGE")),
          ("prox", "prox", "base", "y", "PIN_H", ("PROX_MIN", "FLEX_MAX")),
          ("dist", "dist", "prox", "y", "PIN_H + L_PROX", ("0 deg", "FLEX_MAX"))]

def rect(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

def to_hand(pts, ang_deg, base_r):
    """Station-frame xy points -> hand frame for the station at ang_deg (base_r 0: a frame at the palm centre)."""
    a = math.radians(ang_deg); c, s = math.cos(a), math.sin(a)
    return [((x + base_r) * c - y * s, (x + base_r) * s + y * c) for x, y in pts]

def polar(r, ang_deg):
    a = math.radians(ang_deg); return r * math.cos(a), r * math.sin(a)

# interface angles (deg) for the layout being built
def lug_angles(G):    return [a + 60 for a in G.angles]                 # clamp screws + palm lugs, between fingers
def post_angles(G):   return [a + 45 for a in G.angles]                 # cartridge frame posts
def dowel_angles(G):  return [G.angles[0] - 30, G.angles[1] - 30]       # 2 dowels, asymmetric: one way in
def key_pin_angle(G): return G.angles[-1] + 30                          # mount pin -> floor: hand orientation on the arm

# ── layout shared by the drives and the cage pockets (station frame, or a palm-centre frame for A1) ──
def drive_layout(G):
    P = G.P
    xh = P("R_HORN") - P("BASE_R")                       # servo horn x in the station frame (-15)
    W, D, HE = P("SERVO_W"), P("SERVO_D"), P("HORN_END")
    yS, yP = 0.0, P("SPOOL_D") / 2                       # tier P horn offset so the radial tendon line is tangent to the spool
    zm = P("Z_P_TOP") + P("RATCHET_T") + (P("SPOOL_W") - P("RATCHET_T")) / 2 - 0.5   # tendon height on the drum
    return dict(xh=xh, yS=yS, yP=yP, zm=zm,
                S=rect(xh - W / 2, xh + W / 2, yS - HE, yS + D - HE),
                Pr=rect(xh - W / 2, xh + W / 2, yP - HE, yP + D - HE))

def grow(pts, d):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return rect(min(xs) - d, max(xs) + d, min(ys) - d, max(ys) + d)

def ring_layout(G):
    """A4 ring drive: pinion angle and the servo envelope (hand frame). The servo lies tangentially between two
    fingers, horn at R_RING_PIN, so it clears the centre boss, the tendons and the clamp-screw notch."""
    P = G.P; ar = G.angles[0] + 180; rp = P("R_RING_PIN"); W, D, HE = P("SERVO_W"), P("SERVO_D"), P("HORN_END")
    body = to_hand(rect(rp - W / 2, rp + W / 2, -HE, D - HE), ar, 0)
    return dict(ar=ar, pin=polar(rp, ar), body=body, z_top=P("Z_IF") - P("IF_T"))

# ─────────────────────────────── hand-frame parts ───────────────────────────────
def build_palm(G, c):
    """Palm: face plate (12 bearing stations) + housing shell, one printed body. Cartridge interface on the palm
    side: 3 clamp lugs at the shell bottom (M3 inserts), 2 dowel bosses under the plate, 3 coupler windows."""
    P = G.P; R = P("PALM_D") / 2; br = P("BASE_R"); rin = R - P("SHELL_T")
    b = G.cyl(c, "palm plate", "z", (0, 0), "PALM_D", "-PLATE_T", "PLATE_T")
    G.cyl(c, "palm shell", "z", (0, 0), "PALM_D", "Z_FLOOR", "-(PLATE_T) - (Z_FLOOR)", "join", b)
    G.cyl(c, "palm bay", "z", (0, 0), "PALM_D - 2 * SHELL_T", "Z_FLOOR - 1 mm", "-(PLATE_T) - (Z_FLOOR) + 1 mm", "cut", b)
    n = int(round(P("N_STATIONS")))
    for k in range(n):
        a = 2 * math.pi * k / n; x, y = P("BASE_R") * math.cos(a), P("BASE_R") * math.sin(a)
        G.cyl(c, f"station {k * 360 // n:03d} bearing seat", "z", (x, y), "BRG_OD", "-PLATE_T - 0.1 mm", "BRG_W + 0.1 mm", "cut", b)
        G.cyl(c, f"station {k * 360 // n:03d} shaft hole", "z", (x, y), "SHAFT_D + 2 mm", "-PLATE_T", "PLATE_T + 1 mm", "cut", b)
    zl = P("Z_FLOOR") + P("FLOOR_T"); rl = P("IF_R")
    for la in lug_angles(G):
        G.prism(c, f"clamp lug {la:.0f}", to_hand(rect(rl - 3 - br, rin + 0.5 - br, -P("LUG_W") / 2, P("LUG_W") / 2), la, br),
                zl, zl + P("LUG_H"), "join", b)
        G.cyl(c, f"clamp lug {la:.0f} screw hole", "z", polar(rl, la), "SCREW_D + 0.3 mm", f"{zl - 0.1} mm", "LUG_H + 0.2 mm", "cut", b)
        zn = zl + (P("LUG_H") - P("NUT_T_LUG")) / 2; af = P("NUT_AF")
        G.prism(c, f"clamp lug {la:.0f} nut pocket", to_hand(hexagon(rl - br, 0, af, 30), la, br), zn, zn + P("NUT_T_LUG"), "cut", b)
        G.prism(c, f"clamp lug {la:.0f} nut slot", to_hand(rect(rl - 4 - br, rl - br, -af / 2, af / 2), la, br), zn, zn + P("NUT_T_LUG"), "cut", b)
    for da in dowel_angles(G):
        # The bearing clearance above a boss can isolate it from the plate.
        # Tie it into the inside wall above the interface, leaving the peg
        # and all mating surfaces at their original dimensions.
        G.prism(c, f"dowel boss web {da:.0f}",
                to_hand(rect(rl + 1.45 - br, R - 0.7 - br, -1.6, 1.6), da, br),
                P("Z_IF") + 0.25, -P("PLATE_T") - 0.9, "join", b)
        G.cyl(c, f"dowel boss {da:.0f}", "z", polar(rl, da), "DOWEL_D + 3 mm", "Z_IF", "-(Z_IF) - PLATE_T + 0.5 mm", "join", b)
        G.cyl(c, f"locating peg {da:.0f}", "z", polar(rl, da), "DOWEL_D", "Z_IF - 2.5 mm", "3 mm", "join", b)
    zc, wh, ww = P("Z_CPL"), P("WINDOW_H"), P("WINDOW_W")
    for a in G.angles:
        G.prism(c, f"coupler window {a:.0f}", to_hand(rect(rin - 1 - br, R + 1 - br, -ww / 2, ww / 2), a, br),
                zc - wh / 2, zc + wh / 2, "cut", b)
    # bus-cable exit low on the -y side, above the lug
    G.prism(c, "bus cable exit", rect(-6, 6, -R - 1, -R + P("SHELL_T") + 1), P("Z_FLOOR") + 13, P("Z_FLOOR") + 21, "cut", b)
    return G.tag(c, "structure", "palm", b)

def build_mount(G, c):
    """ISO 9409-1-50-4-M6 adapter. It stays on the arm: the cartridge floor sits on it and the 3 clamp screws come up
    through its rim (outside the Ø63 flange) into the palm lugs. A printed pin keys the hand's orientation."""
    P = G.P
    b = G.cyl(c, "mount plate", "z", (0, 0), "MOUNT_D", "Z_FLOOR - MOUNT_T", "MOUNT_T")
    G.cyl(c, "spigot", "z", (0, 0), "SPIGOT_D - 2 * CLEAR", "Z_FLOOR - MOUNT_T - SPIGOT_H", "SPIGOT_H", "join", b)
    G.cyl(c, "cable bore", "z", (0, 0), "12 mm", "Z_FLOOR - MOUNT_T - SPIGOT_H - 1 mm", "MOUNT_T + SPIGOT_H + 2 mm", "cut", b)
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2; r = P("MOUNT_PCD") / 2
        G.cyl(c, f"M6 clearance #{k + 1}", "z", (r * math.cos(a), r * math.sin(a)), "6.6 mm", "Z_FLOOR - MOUNT_T - 1 mm", "MOUNT_T + 2 mm", "cut", b)
        G.cyl(c, f"M6 head counterbore #{k + 1}", "z", (r * math.cos(a), r * math.sin(a)), "11 mm", "Z_FLOOR - 4 mm", "4.1 mm", "cut", b)
    for la in lug_angles(G):
        G.cyl(c, f"clamp screw clearance {la:.0f}", "z", polar(P("IF_R"), la), "SCREW_D + 0.4 mm", "Z_FLOOR - MOUNT_T - 1 mm", "MOUNT_T + 2 mm", "cut", b)
        G.cyl(c, f"clamp screw head counterbore {la:.0f}", "z", polar(P("IF_R"), la), "6 mm", "Z_FLOOR - MOUNT_T - 0.1 mm", "3.1 mm", "cut", b)
    G.cyl(c, "orientation pin", "z", polar(P("IF_R"), key_pin_angle(G)), "3 mm", "Z_FLOOR - 0.5 mm", "3.5 mm", "join", b)
    return G.tag(c, "structure", "mount", b)

# ── the common cartridge frame ──
def _od(): return "PALM_D - 2 * SHELL_T - 2 * CLEAR"

def _frame(G, c):
    """Floor + interface plate + 3 posts (at finger angle + 45), one body. Interface features that do not depend on
    the cartridge: coupler passages and locating-peg holes in the interface plate."""
    P = G.P; br = P("BASE_R"); zF = P("Z_FLOOR"); zI0 = P("Z_IF") - P("IF_T")
    body = G.cyl(c, "floor", "z", (0, 0), _od(), "Z_FLOOR", "FLOOR_T")
    ip = G.cyl(c, "interface plate", "z", (0, 0), _od(), f"{zI0} mm", "IF_T")
    rp = P("PALM_D") / 2 - P("SHELL_T") - P("CLEAR") - 3.5 - br
    posts = [G.prism(c, f"post {pa:.0f}", to_hand(rect(rp - 3, rp + 3, -3, 3), pa, br), zF + 1, zI0 + 0.5) for pa in post_angles(G)]
    G.join(c, body, [ip] + posts, "frame join")
    for a in G.angles:
        G.cyl(c, f"coupler passage {a:.0f}", "z", polar(br, a), "COUPLER_D + 1 mm", f"{zI0 - 1} mm", "IF_T + 2 mm", "cut", body)
    for da in dowel_angles(G):
        G.cyl(c, f"locating peg hole {da:.0f}", "z", polar(P("IF_R"), da), "DOWEL_D + 0.2 mm", f"{zI0 - 1} mm", "IF_T + 2 mm", "cut", body)
    return body

def _plate(G, c, body, name, z0, pockets, holes, t=3.0):
    """A tier plate joined to the frame: pockets [(pts)], holes [((x, y), d_expr)]."""
    pl = G.cyl(c, name, "z", (0, 0), _od(), f"{z0} mm", f"{t} mm")
    for k, pts in enumerate(pockets):
        G.prism(c, f"{name} pocket {k}", pts, z0 - 1, z0 + t + 1, "cut", pl)
    for k, (xy, d) in enumerate(holes):
        G.cyl(c, f"{name} hole {k}", "z", xy, d, f"{z0 - 1} mm", f"{t + 2} mm", "cut", pl)
    G.join(c, body, [pl], f"{name} join")

def _lock_keys(G, c, body):
    """A3 / A1 swivel lock: a toothed key at each finger, standing on the interface plate exactly where the A6 pinion
    meshes. Its teeth are the pinion's teeth in the swivel-0 mesh, printed with no backlash, chamfered at the top so
    they find the sector's tooth gaps as the palm is lowered on. Positive, rigid, no servo holding."""
    P = G.P; br = P("BASE_R"); rs = P("GEAR_MOD") * P("GEAR_Z") / 2
    for a in G.angles:
        G.prism(c, f"swivel lock key {a:.0f}", to_hand(rect(-rs - 5.5, -rs - 0.1, -4, 4), a, br),
                P("Z_IF") - 1, -P("PLATE_T") - 0.6, "join", body)

def _frame_finish(G, c, body):
    """Cuts every cartridge needs last: lug notches (the palm lugs pass down through them), clamp screw holes and the
    orientation pin hole in the floor, the wiring core."""
    P = G.P; br = P("BASE_R"); zF = P("Z_FLOOR"); w = P("LUG_W") / 2 + 0.8
    for la in lug_angles(G):
        G.prism(c, f"lug notch {la:.0f}", to_hand(rect(P("IF_R") - 3 - P("CLEAR") - 0.5 - br, 8, -w, w), la, br),
                zF + P("FLOOR_T"), P("Z_IF") + 1, "cut", body)
        G.cyl(c, f"clamp screw hole {la:.0f}", "z", polar(P("IF_R"), la), "SCREW_D + 0.4 mm", "Z_FLOOR - 1 mm", "FLOOR_T + 2 mm", "cut", body)
    G.cyl(c, "orientation pin hole", "z", polar(P("IF_R"), key_pin_angle(G)), "3.3 mm", "Z_FLOOR - 0.1 mm", "3.6 mm", "cut", body)
    G.cyl(c, "wiring core", "z", (0, 0), "12 mm", "Z_FLOOR - 1 mm", "Z_S_BOT - (Z_FLOOR) + 1 mm", "cut", body)
    G.tag(c, "structure", "cage", body)

def _tier_p(G, c, body, centre=False):
    """Tier P top plate: flexion-servo pockets (per finger, or one at the palm centre for A1) + tendon holes."""
    P = G.P; L = drive_layout(G); br = P("BASE_R")
    if centre:
        pockets, holes = [grow(L["Pr"], P("CLEAR"))], []
    else:
        pockets = [to_hand(grow(L["Pr"], P("CLEAR")), a, br) for a in G.angles]
        holes = [(polar(br, a), "3 mm") for a in G.angles]
    _plate(G, c, body, "tier P top plate", P("Z_P_TOP") - 3, pockets, holes)

def build_cage_a6(G, c):
    """A6: 3 swivel servos hang in interface-plate pockets and rest on the tier S ledge plate (pockets 2 mm smaller);
    3 flexion servos stand on the floor under the tier P top plate."""
    P = G.P; L = drive_layout(G); br = P("BASE_R"); zI0 = P("Z_IF") - P("IF_T")
    body = _frame(G, c)
    for a in G.angles:
        G.prism(c, f"swivel servo pocket {a:.0f}", to_hand(grow(L["S"], P("CLEAR")), a, br), zI0 - 1, P("Z_IF") + 1, "cut", body)
    _plate(G, c, body, "tier S ledge plate", P("Z_S_BOT") - 3, [to_hand(grow(L["S"], -2.0), a, br) for a in G.angles],
           [(polar(br, a), "3 mm") for a in G.angles])
    _tier_p(G, c, body)
    _frame_finish(G, c, body)

def build_cage_a3(G, c):
    """A3: the A6 tier P (3 flexion servos), no swivel servos, swivels keyed at 0."""
    body = _frame(G, c); _tier_p(G, c, body); _lock_keys(G, c, body); _frame_finish(G, c, body)

def build_cage_a4(G, c):
    """A4: A3's tier P plus the ring drive: the interface plate is cut for the ring's drive gear and the pinion; a
    bridge under it carries the ring axle boss; side cheeks hold the ring servo, which is screwed to the plate."""
    P = G.P; R = ring_layout(G); zI0 = R["z_top"]
    body = _frame(G, c); _tier_p(G, c, body)
    G.cyl(c, "ring drive gear clearance", "z", (0, 0), "GEAR_MOD * RING_Z2 + 3 mm", f"{zI0 - 1} mm", "IF_T + 2 mm", "cut", body)
    G.cyl(c, "ring pinion clearance", "z", R["pin"], "GEAR_MOD * RING_PIN_Z + 3 mm", f"{zI0 - 1} mm", "IF_T + 2 mm", "cut", body)
    br_ = G.prism(c, "ring axle bridge", to_hand(rect(-2, 22, -3, 3), G.angles[0], 0), zI0 - 3, zI0 + 0.1)
    G.cyl(c, "ring axle boss", "z", (0, 0), "8 mm", f"{zI0 - 3} mm", "2.9 mm", "join", br_)
    G.cyl(c, "ring axle screw hole (M3 self-tapping)", "z", (0, 0), "AXLE_D - 0.4 mm", f"{zI0 - 3.1} mm", "3.5 mm", "cut", br_)
    ch = G.prism(c, "ring servo cheeks", grow(R["body"], P("CLEAR") + 2), -40, zI0 + 0.5)
    G.prism(c, "ring servo cheeks bore", grow(R["body"], P("CLEAR")), -41, P("Z_IF") + 1, "cut", ch)
    G.join(c, body, [br_, ch], "ring drive join")
    _frame_finish(G, c, body)

def build_cage_a1(G, c):
    """A1: one flexion servo at the palm centre (same pocket and spool as the others), swivels keyed at 0."""
    body = _frame(G, c); _tier_p(G, c, body, centre=True); _lock_keys(G, c, body); _frame_finish(G, c, body)

def build_ring_a4(G, c):
    """A4 ring gear: one printed part on a Ø3 axle. Upper teeth (RING_Z) mesh all three sector gears at their pinion
    point, so the three swivels turn together and the same way; lower teeth (RING_Z2) take the servo pinion."""
    P = G.P; R = ring_layout(G); zg = -(P("PLATE_T") + 0.5 + P("GEAR_W"))
    ring = G.cyl(c, "ring gear (finger side)", "z", (0, 0), "2 * (BASE_R - GEAR_MOD * GEAR_Z / 2)", f"{zg} mm", "GEAR_W")
    G.cyl(c, "ring gear (drive side)", "z", (0, 0), "GEAR_MOD * RING_Z2", f"{zg - P('GEAR_W')} mm", "GEAR_W", "join", ring)
    G.cyl(c, "ring axle bore", "z", (0, 0), "AXLE_D + 0.4 mm", f"{zg - P('GEAR_W') - 1} mm", "2 * GEAR_W + 2 mm", "cut", ring)
    G.tag(c, "gear", "ring", ring)
    pin = G.cyl(c, "ring servo pinion", "z", R["pin"], "GEAR_MOD * RING_PIN_Z", f"{zg - P('GEAR_W')} mm", "GEAR_W")
    G.cyl(c, "ring pinion hub", "z", R["pin"], "8 mm", f"{R['z_top']} mm", f"{zg - P('GEAR_W') - R['z_top']} mm", "join", pin)
    G.tag(c, "gear", "ring_pinion", pin)
    G.tag(c, "module", "servo_ring", G.prism(c, "XL330 ring servo (envelope)", R["body"], R["z_top"] - P("SERVO_H"), R["z_top"]))

def build_whiffle_a1(G, c):
    """A1 whiffletree: a Y-shaped yoke under the three couplers, pulled at its centre by one line down to the
    standard ratchet spool (built at the palm centre). The yoke tilts freely, so the three tendons share the force
    equally and the line moves by their mean excursion."""
    P = G.P; br = P("BASE_R"); zy = P("Z_YOKE"); w = P("YOKE_W") / 2
    arms = [G.prism(c, f"yoke arm {a:.0f}", to_hand(rect(-br, 3, -w, w), a, br), zy - P("YOKE_T"), zy) for a in G.angles]
    G.join(c, arms[0], arms[1:], "yoke join")
    G.tag(c, "structure", "yoke", arms[0])
    _flex_drive(G, c, zy - P("YOKE_T"), coupler=False)

# ─────────────────────────────── station-frame parts ───────────────────────────────
def _x0x1(G):
    return -G.P("LINK_T") / 2 + G.P("PAD_T"), G.P("LINK_T") / 2     # structure spans x0..x1; the pad sits at -LINK_T/2..x0

def domed_pad(G, c, name, x_face, yh, z0, z1, t_edge=1.5, t_mid=3.5, nz=9):
    """Domed contact pad on a link's palmar face (x_face, pad toward -x), y in [-yh, yh], z in [z0, z1]. Crowned across
    the finger (a smooth arc, extruded along z) and along it (tangent cuts), so it is t_mid thick at the centre and
    t_edge at the rim: the patch grows as the pad presses on the object, which is where the torsional friction for
    two-finger holding comes from. Convex pieces only, so both backends build it."""
    ny = 12
    arc = [(x_face - (t_edge + (t_mid - t_edge) * (1 - (y / yh) ** 2)), y) for y in [-yh + 2 * yh * i / ny for i in range(ny + 1)]]
    pad = G.prism(c, name, [(x_face, yh), (x_face, -yh)] + arc, z0, z1)
    zc, zh = (z0 + z1) / 2, (z1 - z0) / 2; xlo = x_face - t_mid - 20
    f = lambda z: x_face - (t_edge + (t_mid - t_edge) * (1 - ((z - zc) / zh) ** 2))
    df = lambda z: 2 * (t_mid - t_edge) * (z - zc) / zh ** 2
    for k in range(nz):
        zk = z0 + (z1 - z0) * k / (nz - 1); L = lambda z: f(zk) + df(zk) * (z - zk)
        if abs(df(zk)) < 1e-9: continue
        G.prism(c, f"{name} crown {k}", [(xlo, z0 - 1), (L(z0 - 1), z0 - 1), (L(z1 + 1), z1 + 1), (xlo, z1 + 1)],
                -yh - 1, yh + 1, "cut", pad, axis="y")
    return pad

def _pad_pegs(G, c, pad, body, x_face, zs, depth=1.5):
    """No-glue pads: Ø3.0 PETG pegs on the link's palmar face (y +/-3.5, clear of the tendon channel and knot hole on
    y = 0) press into Ø2.8 holes in the back of the TPU pad."""
    for z in zs:
        for y in (-3.5, 3.5):
            G.cyl(c, "pad peg", "x", (y, z), "3 mm", f"{x_face - depth} mm", f"{depth + 0.6} mm", "join", body)
            G.cyl(c, "pad peg hole", "x", (y, z), "2.8 mm", f"{x_face - depth - 0.3} mm", f"{depth + 0.4} mm", "cut", pad)

def _clevis(G, c, z, b, label):
    """Two forks around a pin at height z (y outside the tongue), rounded over the pin, joined to b."""
    P = G.P; yi, yo = P("TONGUE_W") / 2 + P("CLEAR"), P("LINK_W") / 2; e = P("FORK_EXT")
    for side, (ya, yb) in (("+y", (yi, yo)), ("-y", (-yo, -yi))):
        G.prism(c, f"{label} fork {side}", rect(-6, 6, ya, yb), z - e - 1, z, "join", b)
        G.cyl(c, f"{label} fork {side} round", "y", (0, z), "12 mm", f"{ya} mm", f"{yb - ya} mm", "join", b)

def _tongue(G, c, z, name):
    P = G.P; t = P("TONGUE_W"); e = P("FORK_EXT")
    b = G.cyl(c, name, "y", (0, z), "12 mm", "-TONGUE_W / 2", "TONGUE_W")
    G.prism(c, f"{name} neck", rect(-6, 6, -t / 2, t / 2), z, z + e + 1.5, "join", b)
    return b

def hexagon(cx, cy, af, rot_deg=0.0):
    """Hexagon across flats af around (cx, cy); rot_deg 0 puts vertices on the first axis."""
    r = af / math.sqrt(3)
    return [(cx + r * math.cos(math.radians(rot_deg + 60 * k)), cy + r * math.sin(math.radians(rot_deg + 60 * k))) for k in range(6)]

def _pin_hole(G, c, z, b, label, fork=False, vertex="x"):
    """Joint hole for an M3 screw. Tongue: a running hole. Fork: a clearance hole and an M3 nut pocket in the -y outer
    face. The pocket's hexagon points a vertex up in the print orientation (vertex "x" for links printed dorsal face
    down, "z" for the base printed upright), so it needs no support."""
    P = G.P
    if not fork:
        G.cyl(c, f"{label} running hole Ø{P('PIN_RUN'):g}", "y", (0, z), "PIN_RUN", "-LINK_W / 2 - 1 mm", "LINK_W + 2 mm", "cut", b)
        return
    G.cyl(c, f"{label} screw clearance Ø{P('PIN_CLR'):g}", "y", (0, z), "PIN_CLR", "-LINK_W / 2 - 1 mm", "LINK_W + 2 mm", "cut", b)
    y0 = -P("LINK_W") / 2
    G.prism(c, f"{label} M3 nut pocket", hexagon(0, z, P("NUT_AF"), 0 if vertex == "x" else 90), y0 - 1, y0 + P("NUT_T"), "cut", b, axis="y")

def _band_anchor(G, c, b, z0, bar_top, label, xi=None):
    """Dorsal anchor for an O-ring that spans one joint: two side plates and a bar across them. The band wraps the bar
    on the side away from the joint (bar on top when the band pulls up, at the bottom when it pulls down)."""
    P = G.P; xo = P("BAND_X"); yo = P("BAND_Y"); yi = yo - 2; xi = P("LINK_T") / 2 - 1 if xi is None else xi
    for s_, (ya, yb) in (("+y", (yi, yo)), ("-y", (-yo, -yi))):
        G.prism(c, f"{label} band plate {s_}", rect(xi, xo, ya, yb), z0, z0 + 5, "join", b)
    zb = (z0 + 3, z0 + 5) if bar_top else (z0, z0 + 2)
    G.prism(c, f"{label} band bar", rect(xo - 2, xo, -yo, yo), zb[0], zb[1], "join", b)

def _stop_tab(G, c, b, zp, z_surf, stop_deg, label):
    """Hard stop for opening: a tab on the tongue's dorsal side that lands on z_surf (the parent's face below the pin)
    when the joint reaches stop_deg (negative = open past straight). The band preload holds the joint there at rest."""
    P = G.P; xt = P("STOP_X"); a = math.radians(-stop_deg)
    zb = zp + ((z_surf - zp) + xt * math.sin(a)) / math.cos(a) + 0.1
    G.prism(c, f"{label} stop tab", rect(2, xt, -2.3, 2.3), zb, zp, "join", b)

def build_base(G, c):
    """Finger base / station carriage: hollow swivel shaft through the palm bearing, collar, proximal clevis."""
    P = G.P; zh = P("PIN_H")
    b = G.cyl(c, "swivel shaft", "z", (0, 0), "SHAFT_D", "-(PLATE_T + 0.5 mm + GEAR_W)", "PLATE_T + 0.5 mm + GEAR_W + 0.3 mm")
    G.cyl(c, "collar", "z", (0, 0), "14 mm", "0.3 mm", "2.7 mm", "join", b)
    w = P("LINK_W")                                            # bridge under the forks; stays below the tongue's 6 mm radius
    G.prism(c, "clevis bridge", rect(-6, 6, -w / 2, w / 2), 2.9, zh - 6.5, "join", b)
    _clevis(G, c, zh, b, "proximal")
    _band_anchor(G, c, b, 3.5, True, "proximal joint", xi=5.0)
    _pin_hole(G, c, zh, b, "proximal", fork=True, vertex="z")
    G.cyl(c, "tendon bore", "z", (0, 0), "TENDON_D", "-(PLATE_T + 1 mm + GEAR_W)", f"PLATE_T + 1 mm + GEAR_W + {zh - 6.4:g} mm", "cut", b)
    G.tag(c, "structure", "base", b)
    # sector gear: teeth only on the inward side (towards the pinion), so the hub is all that reaches the palm wall
    zg = -(P("PLATE_T") + 0.5 + P("GEAR_W")); rp = P("GEAR_MOD") * P("GEAR_Z") / 2; sd = P("SECTOR_DEG")
    arc = [(rp * math.cos(math.radians(180 + a)), rp * math.sin(math.radians(180 + a))) for a in range(-int(sd), int(sd) + 1, 10)]
    g = G.prism(c, "swivel sector gear", [(0, 0)] + arc, zg, zg + P("GEAR_W"))
    G.cyl(c, "sector gear hub", "z", (0, 0), "HUB_D", f"{zg} mm", "GEAR_W", "join", g)
    G.cyl(c, "sector gear bore", "z", (0, 0), "SHAFT_D", f"{zg - 0.5} mm", "GEAR_W + 1 mm", "cut", g)
    G.tag(c, "gear", "swivel_gear", g)

def build_prox(G, c):
    P = G.P; z1, z2 = P("PIN_H"), P("PIN_H") + P("L_PROX"); e = P("FORK_EXT"); x0, x1 = _x0x1(G); w = P("LINK_W")
    b = _tongue(G, c, z1, "proximal tongue")
    G.prism(c, "proximal beam", rect(x0, x1, -w / 2, w / 2), z1 + e + 1.5, z2 - e - 1, "join", b)
    _clevis(G, c, z2, b, "distal")
    _stop_tab(G, c, b, z1, z1 - 6.5, P("PROX_MIN"), "proximal")
    _band_anchor(G, c, b, z1 + e + 3, False, "proximal joint")
    _band_anchor(G, c, b, z2 - e - 1 - 8, True, "distal joint")
    _pin_hole(G, c, z1, b, "proximal"); _pin_hole(G, c, z2, b, "distal", fork=True, vertex="x")
    G.cyl(c, "tendon channel (moment arm ARM_PROX)", "z", (-P("ARM_PROX"), 0), "TENDON_D", f"{z1 - 7} mm", f"{z2 - z1 + 1} mm", "cut", b)
    G.tag(c, "structure", "prox", b)
    pad = domed_pad(G, c, "proximal pad", x0, w / 2 - 1, z1 + e + 2.5, z2 - e - 2, t_mid=3.0)
    _pad_pegs(G, c, pad, b, x0, (z1 + e + 7.5, z2 - e - 7))
    G.tag(c, "pad", "prox_pad", pad)

def build_dist(G, c):
    P = G.P; z2 = P("PIN_H") + P("L_PROX"); e = P("FORK_EXT"); x0, x1 = _x0x1(G); w = P("LINK_W"); r = P("LINK_T") / 2
    zt = z2 + P("L_DIST") - r                                   # centre of the rounded tip
    b = _tongue(G, c, z2, "distal tongue")
    G.prism(c, "distal beam", rect(x0, x1, -w / 2, w / 2), z2 + e + 1.5, zt, "join", b)
    G.cyl(c, "fingertip", "y", (0, zt), "LINK_T", "-LINK_W / 2", "LINK_W", "join", b)
    _stop_tab(G, c, b, z2, z2 - e - 1, 0.0, "distal")
    _band_anchor(G, c, b, z2 + e + 2, False, "distal joint")
    G.prism(c, "tip pad recess", rect(-P("LINK_T") / 2 - 1, x0, -w / 2 + 1, w / 2 - 1), z2 + e + 2.5, zt + 0.01, "cut", b)
    _pin_hole(G, c, z2, b, "distal")
    G.cyl(c, "tendon channel (moment arm ARM_DIST)", "z", (-P("ARM_DIST"), 0), "TENDON_D", f"{z2 - 7} mm", f"{zt - 6 - z2 + 7} mm", "cut", b)
    G.cyl(c, "tendon anchor (knot) hole", "x", (0, zt - 6), "2 mm", "-LINK_T / 2 - 1 mm", "LINK_T + 2 mm", "cut", b)
    G.tag(c, "structure", "dist", b)
    pad = domed_pad(G, c, "distal pad", x0, w / 2 - 1, z2 + e + 2.5, zt, t_mid=3.5)
    _pad_pegs(G, c, pad, b, x0, (z2 + e + 7, zt - 4))
    G.tag(c, "pad", "dist_pad", pad)


def _coupler(G, c):
    """Keyhole coupler on the cartridge leader + the palm tendon above it (crimp bead hooked into the coupler)."""
    P = G.P; t = 0.5; zc, lc = P("Z_CPL"), P("COUPLER_L")
    G.tag(c, "spool", "coupler", G.cyl(c, "tendon coupler", "z", (0, 0), "COUPLER_D", f"{zc - lc / 2} mm", "COUPLER_L"))
    G.tag(c, "tendon", "tendon_palm", G.cyl(c, "tendon (palm side)", "z", (t / 2, 0), f"{t} mm", f"{zc + lc / 2} mm", f"{5 - zc - lc / 2} mm"))

def _flex_drive(G, c, z_top, coupler=True):
    """Flexion servo + ratchet spool (tier P), idler that turns the leader from vertical to horizontal, leader up to
    z_top. Built in the station frame, or for A1 in a frame at the palm centre (vertical line on the palm axis)."""
    P = G.P; L = drive_layout(G); xh, yP, zm = L["xh"], L["yP"], L["zm"]
    G.tag(c, "module", "servo_flex", G.prism(c, "XL330 flexion servo (envelope)", L["Pr"], P("Z_P_BOT"), P("Z_P_TOP")))
    G.tag(c, "spool", "ratchet_hub", G.cyl(c, "spool ratchet hub", "z", (xh, yP), "RATCHET_D", "Z_P_TOP", "RATCHET_T"))
    G.tag(c, "spool", "spool", G.cyl(c, "tendon spool drum", "z", (xh, yP), "SPOOL_D", "Z_P_TOP + RATCHET_T", "SPOOL_W - RATCHET_T"))
    ri = P("IDLER_D") / 2
    G.tag(c, "spool", "idler", G.cyl(c, "idler", "y", (-ri, zm + ri), "IDLER_D", "-2 mm", "4 mm"))
    t = 0.5                                                     # 0.5 mm PE line, tangent to the idler and the spool
    G.tag(c, "tendon", "leader_vertical", G.cyl(c, "leader (vertical)", "z", (t / 2, 0), f"{t} mm", f"{zm + ri} mm", f"{z_top - zm - ri} mm"))
    G.tag(c, "tendon", "leader_horizontal", G.cyl(c, "leader (horizontal)", "x", (-t / 2, zm - t / 2), f"{t} mm", f"{xh} mm", f"{-ri - xh} mm"))
    if coupler: _coupler(G, c)

def build_drive_flex(G, c):
    """A4 / A3 drive at one finger: the A6 flexion drive without the swivel servo."""
    _flex_drive(G, c, G.P("Z_CPL") - G.P("COUPLER_L") / 2)

def build_drive_a6(G, c):
    """A6 drive at one finger: swivel servo + pinion (tier S) and the flexion drive."""
    P = G.P; L = drive_layout(G); xh, yS = L["xh"], L["yS"]
    zg = -(P("PLATE_T") + 0.5 + P("GEAR_W"))
    G.tag(c, "module", "servo_swivel", G.prism(c, "XL330 swivel servo (envelope)", L["S"], P("Z_S_BOT"), P("Z_S_TOP")))
    pin = G.cyl(c, "swivel pinion", "z", (xh, yS), "GEAR_MOD * GEAR_Z", f"{zg} mm", "GEAR_W")
    G.cyl(c, "pinion hub", "z", (xh, yS), "8 mm", "Z_S_TOP", f"{zg - P('Z_S_TOP')} mm", "join", pin)
    G.tag(c, "gear", "pinion", pin)
    build_drive_flex(G, c)

def build_drive_a1(G, c):
    """A1 at one finger: coupler + leader down to the yoke corner."""
    P = G.P; t = 0.5; zl = P("Z_CPL") - P("COUPLER_L") / 2
    G.tag(c, "tendon", "leader_vertical", G.cyl(c, "leader (to yoke)", "z", (t / 2, 0), f"{t} mm", "Z_YOKE", f"{zl - P('Z_YOKE')} mm"))
    _coupler(G, c)

def build_zero_clip(G, c):
    """Swivel zero clip (tool, one per finger): its slot grips the clevis bridge's flat sides and two pegs drop into
    the unused stations either side, so the finger is held at swivel 0 against the palm itself. Used to zero the A6 /
    A4 swivel servos and to hold the sectors at 0 while the palm is lowered onto any cartridge."""
    P = G.P; br = P("BASE_R"); yi = P("LINK_W") / 2 + P("CLEAR") / 2; xo = P("BAND_X") + 0.5; z0, z1 = 3.2, 5.4
    px, py = br * math.cos(math.radians(30)) - br, br * math.sin(math.radians(30))
    bars = [G.prism(c, "clip bar +y", rect(-9, xo + 3, yi, py + 4), z0, z1), G.prism(c, "clip bar -y", rect(-9, xo + 3, -py - 4, -yi), z0, z1),
            G.prism(c, "clip bar outer", rect(xo, xo + 3, -yi - 0.5, yi + 0.5), z0, z1)]
    for s in (1, -1):
        bars.append(G.cyl(c, f"clip peg {'+' if s > 0 else '-'}y", "z", (px, s * py), "SHAFT_D + 1.6 mm", "-1.8 mm", f"{z0 + 0.1 + 1.8} mm"))
    G.join(c, bars[0], bars[1:], "clip join")
    G.tag(c, "structure", "zero_clip", bars[0])
