"""
extraHand geometry, written ONCE against a small backend interface G, so the same feature list builds
  - the Fusion master model   (ExtraHandFusion.py: named timeline features, live parameter expressions), and
  - an offline preview        (cad/preview.py: trimesh + manifold, for renders and interference checks).

Backend G provides:
  G.P(name)                                   parameter value (mm, deg or unitless)
  G.cyl(comp, name, axis, c, d, a0, ln, op="new", body=None)
        cylinder along x / y / z; c = in-plane centre ((y, z) for x, (x, z) for y, (x, y) for z); d, a0, ln are
        mm numbers or Fusion expressions ("PIN_D + 0.2 mm"); op "new" | "join" | "cut" (join / cut act on body)
  G.prism(comp, name, pts, z0, z1, op="new", body=None)   convex polygon pts [(x, y)] extruded z0 -> z1 (mm)
  G.join(comp, target, tools, name)           boolean union of tool bodies into target
  G.tag(comp, kind, part, body)               finish + export tag; kind: structure | pad | gear | spool | module | tendon
  G.angles                                    finger angles (deg) of the layout being built

Frames (see cad/hand_params.py): hand-frame components (palm, cage, mount) and station-frame components
(base, prox, dist, drive) that the backend places at each finger angle. Kinematics = hand_ablation/trigait.py.
"""
import math

# ── component list: (name, frame, builder); "station" components are instanced at every finger angle ──
def components():
    return [("palm", "hand", build_palm), ("cage_A6", "hand", build_cage_a6), ("mount", "hand", build_mount),
            ("base", "station", build_base), ("prox", "station", build_prox), ("dist", "station", build_dist),
            ("drive_A6", "station", build_drive_a6)]

# joints (child, parent, axis in the station frame, origin z expression, range parameter names)
JOINTS = [("swivel", "base", "palm", "z", "0 mm", ("-SWIVEL_RANGE", "SWIVEL_RANGE")),
          ("prox", "prox", "base", "y", "PIN_H", ("PROX_MIN", "FLEX_MAX")),
          ("dist", "dist", "prox", "y", "PIN_H + L_PROX", ("0 deg", "FLEX_MAX"))]

def rect(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

def to_hand(pts, ang_deg, base_r):
    """Station-frame xy points -> hand frame for the station at ang_deg."""
    a = math.radians(ang_deg); c, s = math.cos(a), math.sin(a)
    return [((x + base_r) * c - y * s, (x + base_r) * s + y * c) for x, y in pts]

# ── station-frame layout shared by the drive and the cage pockets ──
def drive_layout(G):
    P = G.P
    xh = P("R_HORN") - P("BASE_R")                       # servo horn x in the station frame (-15)
    W, D, HE = P("SERVO_W"), P("SERVO_D"), P("HORN_END")
    yS, yP = 0.0, P("SPOOL_D") / 2                       # tier P horn offset so the radial tendon line is tangent to the spool
    zm = P("Z_P_TOP") + P("SPOOL_W") / 2                 # tendon height in the spool layer
    return dict(xh=xh, yS=yS, yP=yP, zm=zm,
                S=rect(xh - W / 2, xh + W / 2, yS - HE, yS + D - HE),
                Pr=rect(xh - W / 2, xh + W / 2, yP - HE, yP + D - HE))

def grow(pts, d):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return rect(min(xs) - d, max(xs) + d, min(ys) - d, max(ys) + d)

# ─────────────────────────────── hand-frame parts ───────────────────────────────
def build_palm(G, c):
    """Palm: face plate (12 bearing stations) + housing shell, one printed body."""
    P = G.P; R = P("PALM_D") / 2; T = P("PLATE_T")
    b = G.cyl(c, "palm plate", "z", (0, 0), "PALM_D", "-PLATE_T", "PLATE_T")
    G.cyl(c, "palm shell", "z", (0, 0), "PALM_D", "Z_FLOOR", "-(PLATE_T) - (Z_FLOOR)", "join", b)
    G.cyl(c, "palm bay", "z", (0, 0), "PALM_D - 2 * SHELL_T", "Z_FLOOR - 1 mm", "-(PLATE_T) - (Z_FLOOR) + 1 mm", "cut", b)
    n = int(round(P("N_STATIONS")))
    for k in range(n):
        a = 2 * math.pi * k / n; x, y = P("BASE_R") * math.cos(a), P("BASE_R") * math.sin(a)
        G.cyl(c, f"station {k * 360 // n:03d} bearing seat", "z", (x, y), "BRG_OD", "-PLATE_T - 0.1 mm", "BRG_W + 0.1 mm", "cut", b)
        G.cyl(c, f"station {k * 360 // n:03d} shaft hole", "z", (x, y), "SHAFT_D + 2 mm", "-PLATE_T", "PLATE_T + 1 mm", "cut", b)
    # bus-cable exit low on the -y side
    G.prism(c, "bus cable exit", rect(-6, 6, -R - 1, -R + P("SHELL_T") + 1), P("Z_FLOOR") + 3, P("Z_FLOOR") + 11, "cut", b)
    return G.tag(c, "structure", "palm", b)

def build_cage_a6(G, c):
    """A6 cartridge cage, a light printed frame: floor, tier-P top plate, tier-S ledge plate and top plate, tied by
    posts at the shell between stations. Servo pockets = the drive's envelopes + CLEAR (the ledge plate's pockets are
    2 mm smaller, so the swivel servos rest on a lip); tier-P servos stand on the floor. One body, swapped as a unit."""
    P = G.P; L = drive_layout(G); cl = P("CLEAR"); br = P("BASE_R"); angles = G.angles
    od = "PALM_D - 2 * SHELL_T - 2 * CLEAR"; pt = 3.0
    zS0, zS1, zP0, zP1, zF = P("Z_S_BOT"), P("Z_S_TOP"), P("Z_P_BOT"), P("Z_P_TOP"), P("Z_FLOOR")
    cage = G.cyl(c, "floor", "z", (0, 0), od, "Z_FLOOR", "FLOOR_T")
    plates = [("tier P top plate", zP1 - pt, "Pr", cl), ("tier S ledge plate", zS0 - pt, "S", -2.0), ("tier S top plate", zS1 - pt, "S", cl)]
    for name, z0, key, grow_by in plates:
        pl = G.cyl(c, name, "z", (0, 0), od, f"{z0} mm", f"{pt} mm")
        for a in angles:
            G.prism(c, f"{name} pocket {a:.0f}", to_hand(grow(L[key], grow_by), a, br), z0 - 1, z0 + pt + 1, "cut", pl)
            x, y = br * math.cos(math.radians(a)), br * math.sin(math.radians(a))
            G.cyl(c, f"{name} tendon hole {a:.0f}", "z", (x, y), "3 mm", f"{z0 - 1} mm", f"{pt + 2} mm", "cut", pl)
        G.join(c, cage, [pl], f"{name} join")
    rp = P("PALM_D") / 2 - P("SHELL_T") - cl - 3.5 - br                # post centre in the frame of a station at a + 60
    for a in angles:
        post = G.prism(c, f"post {a + 60:.0f}", to_hand(rect(rp - 3, rp + 3, -3, 3), a + 60, br), zF + 1, zS1 - 0.5)
        G.join(c, cage, [post], f"post {a + 60:.0f} join")
    G.cyl(c, "wiring core", "z", (0, 0), "12 mm", "Z_FLOOR - 1 mm", "-(Z_FLOOR) + 1 mm", "cut", cage)
    G.tag(c, "structure", "cage", cage)

def build_mount(G, c):
    """ISO 9409-1-50-4-M6 adapter to the arm's tool flange."""
    P = G.P
    b = G.cyl(c, "mount plate", "z", (0, 0), "MOUNT_D", "Z_FLOOR - MOUNT_T", "MOUNT_T")
    G.cyl(c, "spigot", "z", (0, 0), "SPIGOT_D - 2 * CLEAR", "Z_FLOOR - MOUNT_T - SPIGOT_H", "SPIGOT_H", "join", b)
    G.cyl(c, "cable bore", "z", (0, 0), "12 mm", "Z_FLOOR - MOUNT_T - SPIGOT_H - 1 mm", "MOUNT_T + SPIGOT_H + 2 mm", "cut", b)
    for k in range(4):
        a = math.pi / 4 + k * math.pi / 2; r = P("MOUNT_PCD") / 2
        G.cyl(c, f"M6 clearance #{k + 1}", "z", (r * math.cos(a), r * math.sin(a)), "6.6 mm", "Z_FLOOR - MOUNT_T - 1 mm", "MOUNT_T + 2 mm", "cut", b)
        G.cyl(c, f"M6 head counterbore #{k + 1}", "z", (r * math.cos(a), r * math.sin(a)), "11 mm", "Z_FLOOR - 4 mm", "4.1 mm", "cut", b)
    return G.tag(c, "structure", "mount", b)

# ─────────────────────────────── station-frame parts ───────────────────────────────
def _x0x1(G):
    return -G.P("LINK_T") / 2 + G.P("PAD_T"), G.P("LINK_T") / 2     # structure spans x0..x1; the pad sits at -LINK_T/2..x0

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

def _pin_hole(G, c, z, b, label):
    G.cyl(c, f"{label} pin Ø{G.P('PIN_D'):g}", "y", (0, z), "PIN_D + 0.1 mm", "-LINK_W / 2 - 1 mm", "LINK_W + 2 mm", "cut", b)

def build_base(G, c):
    """Finger base / station carriage: hollow swivel shaft through the palm bearing, collar, proximal clevis."""
    P = G.P; zh = P("PIN_H")
    b = G.cyl(c, "swivel shaft", "z", (0, 0), "SHAFT_D", "-(PLATE_T + 0.5 mm + GEAR_W)", "PLATE_T + 0.5 mm + GEAR_W + 0.3 mm")
    G.cyl(c, "collar", "z", (0, 0), "14 mm", "0.3 mm", "2.7 mm", "join", b)
    w = P("LINK_W")                                            # bridge under the forks; stays below the tongue's 6 mm radius
    G.prism(c, "clevis bridge", rect(-6, 6, -w / 2, w / 2), 2.9, zh - 6.5, "join", b)
    _clevis(G, c, zh, b, "proximal")
    _pin_hole(G, c, zh, b, "proximal")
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
    _pin_hole(G, c, z1, b, "proximal"); _pin_hole(G, c, z2, b, "distal")
    G.cyl(c, "tendon channel (moment arm ARM_PROX)", "z", (-P("ARM_PROX"), 0), "TENDON_D", f"{z1 - 7} mm", f"{z2 - z1 + 1} mm", "cut", b)
    G.tag(c, "structure", "prox", b)
    pad = G.prism(c, "proximal pad", rect(-P("LINK_T") / 2, x0, -w / 2 + 1, w / 2 - 1), z1 + e + 2.5, z2 - e - 2)
    G.tag(c, "pad", "prox_pad", pad)

def build_dist(G, c):
    P = G.P; z2 = P("PIN_H") + P("L_PROX"); e = P("FORK_EXT"); x0, x1 = _x0x1(G); w = P("LINK_W"); r = P("LINK_T") / 2
    zt = z2 + P("L_DIST") - r                                   # centre of the rounded tip
    b = _tongue(G, c, z2, "distal tongue")
    G.prism(c, "distal beam", rect(x0, x1, -w / 2, w / 2), z2 + e + 1.5, zt, "join", b)
    G.cyl(c, "fingertip", "y", (0, zt), "LINK_T", "-LINK_W / 2", "LINK_W", "join", b)
    G.prism(c, "tip pad recess", rect(-P("LINK_T") / 2 - 1, x0, -w / 2 + 1, w / 2 - 1), z2 + e + 2.5, zt + 0.01, "cut", b)
    _pin_hole(G, c, z2, b, "distal")
    G.cyl(c, "tendon channel (moment arm ARM_DIST)", "z", (-P("ARM_DIST"), 0), "TENDON_D", f"{z2 - 7} mm", f"{zt - 6 - z2 + 7} mm", "cut", b)
    G.cyl(c, "tendon anchor (knot) hole", "x", (0, zt - 6), "2 mm", "-LINK_T / 2 - 1 mm", "LINK_T + 2 mm", "cut", b)
    G.tag(c, "structure", "dist", b)
    pad = G.prism(c, "distal pad", rect(-P("LINK_T") / 2, x0, -w / 2 + 1, w / 2 - 1), z2 + e + 2.5, zt)
    G.tag(c, "pad", "dist_pad", pad)

def build_drive_a6(G, c):
    """A6 drive at one station: swivel servo + pinion (tier S), flexion servo + spool (tier P), idler, tendon path."""
    P = G.P; L = drive_layout(G); xh, yS, yP, zm = L["xh"], L["yS"], L["yP"], L["zm"]
    zg = -(P("PLATE_T") + 0.5 + P("GEAR_W"))
    G.tag(c, "module", "servo_swivel", G.prism(c, "XL330 swivel servo (envelope)", L["S"], P("Z_S_BOT"), P("Z_S_TOP")))
    pin = G.cyl(c, "swivel pinion", "z", (xh, yS), "GEAR_MOD * GEAR_Z", f"{zg} mm", "GEAR_W")
    G.cyl(c, "pinion hub", "z", (xh, yS), "8 mm", "Z_S_TOP", f"{zg - P('Z_S_TOP')} mm", "join", pin)
    G.tag(c, "gear", "pinion", pin)
    G.tag(c, "module", "servo_flex", G.prism(c, "XL330 flexion servo (envelope)", L["Pr"], P("Z_P_BOT"), P("Z_P_TOP")))
    G.tag(c, "spool", "spool", G.cyl(c, "tendon spool", "z", (xh, yP), "SPOOL_D", "Z_P_TOP", "SPOOL_W"))
    ri = P("IDLER_D") / 2
    G.tag(c, "spool", "idler", G.cyl(c, "idler", "y", (-ri, zm + ri), "IDLER_D", "-2 mm", "4 mm"))
    t = 0.5                                                     # 0.5 mm PE line, tangent to the idler and the spool
    G.tag(c, "tendon", "tendon_vertical", G.cyl(c, "tendon (vertical)", "z", (t / 2, 0), f"{t} mm", f"{zm + ri} mm", f"{5 - zm - ri} mm"))
    G.tag(c, "tendon", "tendon_horizontal", G.cyl(c, "tendon (horizontal)", "x", (-t / 2, zm - t / 2), f"{t} mm", f"{xh} mm", f"{-ri - xh} mm"))
