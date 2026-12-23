"""
extraHand linkage finger (variant L): a coupled four-bar finger driven by a push rod, for bench comparison with the
tendon finger. Same palm interface as the tendon finger (Ø5 swivel shaft, collar, sector gear); everything above
the palm is new. Written against the same backend G as extrahand_geometry.py.

Mechanism (station frame: z along the finger, +x dorsal, -x palmar, y across the finger):
  push rod     steel, clamped to the slider (Ø2 in a Ø2.4 bore), down the hollow swivel shaft
  slider       slides in a channel in the base; pulling the rod down closes the finger
  drive link   slider -> crank pin K on the proximal link (slider-crank: r 4.5, link 12.5, stroke 7.1 mm)
  coupler      base pivot B0 -> distal pivot D (four-bar; the distal follows the proximal within about 1 deg)
Layers across the finger (y, mm):
  proximal side plates   |y| 4.6 .. 7.0
  link layer             -4.4 .. -1.4   (drive link and coupler)
  tongue layer           -1.2 .. 4.4    (base tongue at the proximal pin, distal tongue at the distal pin)
Pins: M3 x 16 screws at the two finger joints (head -y, nut pocket +y) and a shortened M3 screw at K.
B0 and D are printed. The slider and drive link print as one print-in-place part (the slider pin is captive in the link with 0.3 mm clearance). No
glue anywhere. Sizes came from a kinematics search (see cad/linkfinger.py); they are module constants here, not
Fusion parameters, while the variant is a bench prototype.
"""
import math

LF = dict(
    H=23.0,                      # proximal pin height (the slider needs the room; the tendon finger uses PIN_H 12)
    LP=45.0, LD=35.0,            # link lengths (same as the tendon finger)
    PLATE=(4.6, 7.0), LINK=(-4.4, -1.4), TONGUE=(-1.2, 4.4),
    R_CRANK=4.5, PHI=152.5,      # crank pin K on the proximal link: radius and direction at 0 deg (180 = palmar)
    L_DRIVE=12.5,                # drive link, slider pin to K
    B0=(5.0, 45.0),              # base pivot: radius, direction from the proximal pin (0 = dorsal, 90 = up)
    D=(5.0, 150.0),              # distal pivot: radius, direction from the distal pin in the distal frame
    PIN=3.0, PIN_HOLE=3.4,       # printed pins at B0 and D, and their holes in the coupler
    KPIN=3.0, KPIN_HOLE=3.4,     # steel crank pin on the proximal plate, and its running hole
    SPIN=3.3, SPIN_HOLE=3.9,     # slider pin (printed on the slider) and its print-in-place clearance hole in the link
    ROD_D=2.0, ROD_BORE=2.4, ROD_TAIL=12.0,  # steel push rod; it sticks out this far below the shaft
    RING=2.6,                    # link end radius around a pin
    BODY_TOP=-7.3,               # base body top, relative to the proximal pin (the plates sweep above it)
    FLOOR=-19.0,                 # slider channel floor, relative to the proximal pin (clears the drive link ring at full curl)
    SLIDER_H=4.0, SLIDER_CLAMP_Y=3.0, SLIDER_CLAMP_SEAT=7.3,
    SLIDER_CLAMP_LEFT=-7.3, SLIDER_SOCKET_SEAT=-0.6,
    K_SCREW_SEAT=-8.5, K_SCREW_LENGTH=7.0,
    CH_X=3.4, CH_Y=(-6.7, 1.5),  # slider channel half-width in x, and its y range
)

# Cut from the Ø2 × 100 stock. The straight rod extends from the pusher
# socket to the fixed shoulder inside the slider.
ROD_LENGTH = 35.13


class _LazyPads:
    """domed_pad / _pad_pegs live in extrahand_geometry.py (which imports this module), so look them up at call time."""
    def __getattr__(self, n):
        import extrahand_geometry; return getattr(extrahand_geometry, n)
G_pads = _LazyPads()

def rot(v, th):
    """Flexion rotation in the (x, z) plane: positive curls the tip toward -x (palmar)."""
    x, z = v; c, s = math.cos(th), math.sin(th)
    return (x * c - z * s, x * s + z * c)

def polar(r, deg):
    return (r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg)))

def add(a, b): return (a[0] + b[0], a[1] + b[1])

def kin(th):
    """Pose of the linkage at proximal angle th (rad): dict of points (x, z) and the distal angle q2."""
    H, LP = LF["H"], LF["LP"]
    P1 = (0.0, H); P2 = add(P1, rot((0.0, LP), th))
    K = add(P1, rot(polar(LF["R_CRANK"], LF["PHI"]), th))
    S = (0.0, K[1] - math.sqrt(LF["L_DRIVE"] ** 2 - K[0] ** 2))
    B0 = add(P1, polar(*LF["B0"])); Dl = polar(*LF["D"])
    L = math.dist(add((0.0, H + LP), Dl), B0)
    f = lambda q: math.dist(add(P2, rot(Dl, th + q)), B0) - L
    q, best = None, None
    for i in range(-60, 151):                                 # bracket the root nearest q2 = th
        a, b = math.radians(i), math.radians(i + 1)
        fa, fb = f(a), f(b)
        if fa == 0 or fa * fb < 0:
            lo, hi = a, b
            for _ in range(60):
                m = (lo + hi) / 2
                if f(lo) * f(m) <= 0: hi = m
                else: lo = m
            r_ = (lo + hi) / 2
            if best is None or abs(r_ - th) < abs(best - th): best = r_
    q = best
    D = add(P2, rot(Dl, th + q)) if q is not None else None
    return dict(P1=P1, P2=P2, K=K, S=S, B0=B0, D=D, q2=q, L=L)

def hull(pts):
    """Convex hull (monotone chain), counter-clockwise, no numpy (runs inside Fusion)."""
    p = sorted(set((round(x, 5), round(y, 5)) for x, y in pts))
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in p:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0: lo.pop()
        lo.append(q)
    for q in reversed(p):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0: up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]

def circ(c, r, n=24): return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]

def stadium(c1, r1, c2, r2): return hull(circ(c1, r1) + circ(c2, r2))

def hexagon(cx, cz, af, rot_deg=0.0):
    r = af / math.sqrt(3)
    return [(cx + r * math.cos(math.radians(rot_deg + 60 * k)), cz + r * math.sin(math.radians(rot_deg + 60 * k))) for k in range(6)]

def _joint_screw(G, c, b, z, label, running=False, nut=False, vertex=0.0):
    """M3 joint screw along y at (0, z): running hole (part turns on the screw) or clearance hole + nut pocket on +y."""
    P = G.P
    if running:
        G.cyl(c, f"{label} running hole", "y", (0, z), "PIN_RUN", "-LINK_W / 2 - 1 mm", "LINK_W + 2 mm", "cut", b); return
    G.cyl(c, f"{label} screw clearance", "y", (0, z), "PIN_CLR", "-LINK_W / 2 - 1 mm", "LINK_W + 2 mm", "cut", b)
    if nut:
        y1 = P("LINK_W") / 2
        G.prism(c, f"{label} M3 nut pocket", hexagon(0, z, P("NUT_AF"), vertex), y1 - P("NUT_T"), y1 + 1, "cut", b, axis="y")

# ─────────────────────────────── parts (home pose: finger straight) ───────────────────────────────
def build_base_L(G, c):
    """Base: the tendon finger's shaft, collar and sector gear; a body with the slider channel; a tongue (tongue
    layer) that carries the proximal pin and the coupler's base pivot B0 with its printed pin."""
    P = G.P; k = kin(0.0); H = LF["H"]; yt0, yt1 = LF["TONGUE"]; yl0, yl1 = LF["LINK"]
    b = G.cyl(c, "swivel shaft", "z", (0, 0), "SHAFT_D", "-(PLATE_T + 0.5 mm + GEAR_W)", "PLATE_T + 0.5 mm + GEAR_W + 0.3 mm")
    G.cyl(c, "collar", "z", (0, 0), "14 mm", "0.3 mm", "2.7 mm", "join", b)
    G.prism(c, "body", [(-6.5, -8), (6.5, -8), (6.5, 8), (-6.5, 8)], 2.9, H + LF["BODY_TOP"], "join", b)
    # tongue: neck on the dorsal side (clear of the crank pin's sweep), ring round the pin, lobe round B0
    G.prism(c, "tongue neck", [(3.8, H + LF["BODY_TOP"] - 0.5), (6.5, H + LF["BODY_TOP"] - 0.5), (6.5, H), (3.8, H)], yt0, yt1, "join", b, axis="y")
    G.prism(c, "tongue ring + B0 lobe", stadium(k["P1"], 3.6, k["B0"], LF["RING"]), yt0, yt1, "join", b, axis="y")
    G.prism(c, "tongue ring to neck", hull(circ(k["P1"], 3.6) + [(3.8, H - 1), (6.5, H - 1), (6.5, H + 1), (3.8, H + 1)]), yt0, yt1, "join", b, axis="y")
    G.cyl(c, "B0 pin (printed)", "y", k["B0"], f"{LF['PIN']} mm", f"{yl0 + 0.2} mm", f"{yt0 - yl0 - 0.2 + 0.3} mm", "join", b)
    _joint_screw(G, c, b, H, "proximal", running=True)
    # Extended slider-clamp clearance stays above the swivel bearing.
    G.prism(c, "slider clamp housing", [(-10, -1.55), (11.7, -1.55), (11.7, 6.8), (-10, 6.8)],
            1.5, H + LF["BODY_TOP"], "join", b)
    G.prism(c, "steel rod slider clamp channel", [(-9.1, -1.27), (10.55, -1.27), (10.55, 5.95), (-9.1, 5.95)],
            3.4, H + LF["BODY_TOP"] + 1, "cut", b)
    G.prism(c, "proximal pad swing relief", [(-10.1, -1.6), (-8.15, -1.6), (-8.15, 6.85), (-10.1, 6.85)],
            13.55, H + LF["BODY_TOP"] + 0.1, "cut", b)
    G.prism(c, "proximal cheek swing relief", [(-10.1, -8.1), (-6.35, -8.1), (-6.35, -4.45), (-10.1, -4.45)],
            14.2, H + LF["BODY_TOP"] + 0.1, "cut", b)
    G.prism(c, "proximal cheek corner relief", [(-3.5, -8.1), (0.1, -8.1), (0.1, -6.6), (-3.5, -6.6)],
            15.3, H + LF["BODY_TOP"] + 0.1, "cut", b)
    # The wide clamp clearance crosses the original tongue neck. Carry the
    # neck outboard of the clamp, then bridge back above its highest position.
    G.prism(c, "dorsal neck support", [(6.4, 5.95), (9.4, 5.95), (9.4, 7.7), (6.4, 7.7)],
            12.0, 19.5, "join", b)
    G.prism(c, "dorsal neck bridge", [(6.25, -1.1), (9.4, -1.1), (9.4, 7.7), (6.25, 7.7)],
            16.95, 19.5, "join", b)
    G.prism(c, "dorsal neck inner shoulder", [(4.8, -1.1), (7.15, -1.1), (7.15, 4.35), (4.8, 4.35)],
            16.95, 21.3, "join", b)
    # slider channel + rod bore
    x, (y0, y1) = LF["CH_X"], LF["CH_Y"]
    G.prism(c, "slider channel", [(-x, y0), (x, y0), (x, y1), (-x, y1)], H + LF["FLOOR"], H + LF["BODY_TOP"] + 1, "cut", b)
    G.prism(c, "drive link flare", [(-5.4, LF["LINK"][0] - 0.3), (x, LF["LINK"][0] - 0.3), (x, LF["LINK"][1] + 0.3), (-5.4, LF["LINK"][1] + 0.3)],
            H - 12.0, H + LF["BODY_TOP"] + 1, "cut", b)
    G.cyl(c, "push rod bore", "z", (0, 0), f"{LF['ROD_BORE']} mm", "-(PLATE_T + 1 mm + GEAR_W)", f"PLATE_T + 1 mm + GEAR_W + {H + LF['FLOOR'] + 0.5:g} mm", "cut", b)
    G.tag(c, "structure", "base_L", b)
    zg = -(P("PLATE_T") + 0.5 + P("GEAR_W")); rp = P("GEAR_MOD") * P("GEAR_Z") / 2; sd = P("SECTOR_DEG")
    arc = [(rp * math.cos(math.radians(180 + a)), rp * math.sin(math.radians(180 + a))) for a in range(-int(sd), int(sd) + 1, 10)]
    g = G.prism(c, "swivel sector gear", [(0, 0)] + arc, zg, zg + P("GEAR_W"))
    G.cyl(c, "sector gear hub", "z", (0, 0), "HUB_D", f"{zg} mm", "GEAR_W", "join", g)
    G.cyl(c, "sector gear bore", "z", (0, 0), "SHAFT_D", f"{zg - 0.5} mm", "GEAR_W + 1 mm", "cut", g)
    G.tag(c, "gear", "swivel_gear", g)

PROX_WEBS = [  # (x0, x1, z0, z1) relative to the proximal pin: plate joiners, placed clear of the coupler's sweep
    (5.0, 7.0, 20.0, 38.0),      # dorsal web: the coupler stays palmar of x 4.1 above z 18; stops short of the distal tongue
    (-7.0, -5.0, 8.0, 18.0),     # palmar web (the pad sits on it): the coupler stays dorsal of x -2.7 below z 18
]

def build_prox_L(G, c):
    """Proximal link: two side plates (stadium round both pins) joined by webs; printed crank pin K on the -y plate."""
    P = G.P; k = kin(0.0); H, LP = LF["H"], LF["LP"]; yp0, yp1 = LF["PLATE"]; yl0, yl1 = LF["LINK"]
    prof = stadium(k["P1"], 7.0, k["P2"], 6.5)
    b = G.prism(c, "plate -y", prof, -yp1, -yp0, axis="y")
    G.prism(c, "plate +y", prof, yp0, yp1, "join", b, axis="y")
    for i, (x0, x1, z0, z1) in enumerate(PROX_WEBS):
        G.prism(c, f"web {i}", [(x0, z0 + H), (x1, z0 + H), (x1, z1 + H), (x0, z1 + H)], -yp0 - 0.5, yp0 + 0.5, "join", b, axis="y")
    kx, kz = k["K"]
    seat = LF["K_SCREW_SEAT"]
    G.cyl(c, "K screw boss", "y", k["K"], 7.0, seat, -yp1 - seat + 0.3, "join", b)
    G.cyl(c, "K screw clearance", "y", k["K"], P("PIN_CLR"), seat - 0.2, -yp0 - seat + 0.4, "cut", b)
    G.prism(c, "K nut pocket", hexagon(kx, kz, P("NUT_AF")), seat - 0.1, seat + 2.25, "cut", b, axis="y")
    _joint_screw(G, c, b, H, "proximal", nut=True, vertex=0.0)
    _joint_screw(G, c, b, H + LP, "distal", nut=True, vertex=0.0)
    G.tag(c, "structure", "prox_L", b)
    px0, px1, pz0, pz1 = PROX_WEBS[1]
    pad = G_pads.domed_pad(G, c, "proximal pad", px0, P("LINK_W") / 2 - 1, pz0 + H + 1, pz1 + H - 1, t_mid=3.0)
    G_pads._pad_pegs(G, c, pad, b, px0, (pz0 + H + 3, pz1 + H - 3))
    G.tag(c, "pad", "prox_pad_L", pad)

def build_dist_L(G, c):
    """Distal link: tongue (tongue layer) round the distal pin with the D lobe and its printed pin, then the
    tendon finger's beam, fingertip and pad recess."""
    P = G.P; k = kin(0.0); H, LP, LD = LF["H"], LF["LP"], LF["LD"]; yt0, yt1 = LF["TONGUE"]; yl0, yl1 = LF["LINK"]
    z2 = H + LP; e = P("FORK_EXT"); x0, x1 = -P("LINK_T") / 2 + P("PAD_T"), P("LINK_T") / 2; w = P("LINK_W"); r = P("LINK_T") / 2
    zt = z2 + LD - r
    b = G.prism(c, "tongue + D lobe", stadium(k["P2"], 6.0, k["D"], LF["RING"]), yt0, yt1, axis="y")
    G.prism(c, "tongue neck", [(-6, z2), (6, z2), (6, z2 + e + 2.5), (-6, z2 + e + 2.5)], yt0, yt1, "join", b, axis="y")
    G.cyl(c, "D pin (printed)", "y", k["D"], f"{LF['PIN']} mm", f"{yl0 + 0.2} mm", f"{yt0 - yl0 - 0.2 + 0.3} mm", "join", b)
    G.prism(c, "distal beam", [(x0, -w / 2), (x1, -w / 2), (x1, w / 2), (x0, w / 2)], z2 + e + 1.5, zt, "join", b)
    G.cyl(c, "fingertip", "y", (0, zt), "LINK_T", "-LINK_W / 2", "LINK_W", "join", b)
    G.prism(c, "tip pad recess", [(-r - 1, -w / 2 + 1), (x0, -w / 2 + 1), (x0, w / 2 - 1), (-r - 1, w / 2 - 1)], z2 + e + 2.5, zt + 0.01, "cut", b)
    _joint_screw(G, c, b, z2, "distal", running=True)
    G.tag(c, "structure", "dist_L", b)
    pad = G_pads.domed_pad(G, c, "distal pad", x0, w / 2 - 1, z2 + e + 2.5, zt, t_mid=3.5)
    G_pads._pad_pegs(G, c, pad, b, x0, (z2 + e + 7, zt - 4))
    G.tag(c, "pad", "dist_pad_L", pad)

def build_coupler_L(G, c):
    """Coupler bar B0 -> D (link layer), riding on the printed pins."""
    k = kin(0.0); yl0, yl1 = LF["LINK"]
    b = G.prism(c, "coupler bar", stadium(k["B0"], LF["RING"], k["D"], LF["RING"]), yl0, yl1, axis="y")
    for nm in ("B0", "D"):
        G.cyl(c, f"coupler hole {nm}", "y", k[nm], f"{LF['PIN_HOLE']} mm", f"{yl0 - 1} mm", f"{yl1 - yl0 + 2} mm", "cut", b)
    G.tag(c, "structure", "coupler_L", b)

def build_drivelink_L(G, c):
    """Drive link slider pin S -> crank pin K (link layer)."""
    k = kin(0.0); yl0, yl1 = LF["LINK"]
    b = G.prism(c, "drive link", stadium(k["S"], LF["RING"] - 0.2, k["K"], LF["RING"] - 0.2), yl0, yl1, axis="y")
    G.cyl(c, "drive link hole K", "y", k["K"], f"{LF['KPIN_HOLE']} mm", f"{yl0 - 1} mm", f"{yl1 - yl0 + 2} mm", "cut", b)
    G.cyl(c, "drive link hole S (print-in-place)", "y", k["S"], f"{LF['SPIN_HOLE']} mm", f"{yl0 - 1} mm", f"{yl1 - yl0 + 2} mm", "cut", b)
    G.tag(c, "structure", "drivelink_L", b)

def build_slider_L(G, c):
    """Print the slider cheeks and captive hinge with the drive link. Clamp the steel rod after printing."""
    k = kin(0.0); S = k["S"]; h = LF["SLIDER_H"]; yl0, yl1 = LF["LINK"]; x = LF["CH_X"] - 0.2; y0, y1 = LF["CH_Y"]
    z0, z1 = S[1] - h / 2, S[1] + h / 2
    g = 0.35                     # print-in-place gap between the cheeks and the drive link
    b = G.prism(c, "slider cheek -y", [(-x, y0 + 0.2), (x, y0 + 0.2), (x, yl0 - g), (-x, yl0 - g)], z0, z1)
    G.prism(c, "slider cheek +y", [(-x, yl1 + g), (x, yl1 + g), (x, y1 - 0.2), (-x, y1 - 0.2)], z0, z1, "join", b)
    G.prism(c, "slider wall", [(LF["RING"] + 0.2, y0 + 0.2), (x, y0 + 0.2), (x, y1 - 0.2), (LF["RING"] + 0.2, y1 - 0.2)], z0, z1, "join", b)
    G.cyl(c, "slider pin S (printed)", "y", S, f"{LF['SPIN']} mm", f"{y0 + 0.3} mm", f"{y1 - y0 - 0.6} mm", "join", b)
    xmin, xmax = LF["SLIDER_CLAMP_LEFT"], LF["SLIDER_CLAMP_SEAT"]
    sy = LF["SLIDER_CLAMP_Y"]
    clamp = [(xmin, 0.65), (-3.1, -1.12), (3.1, -1.12), (xmax, 0.65), (xmax, 5.6), (xmin, 5.6)]
    G.prism(c, "rod clamp jaws", clamp, S[1] - 2.9, S[1] + 2.9, "join", b)
    G.prism(c, "proximal plate clearance at slider top",
            [(-3.6, 4.34), (3.6, 4.34), (3.6, 5.7), (-3.6, 5.7)],
            S[1] + 1.95, S[1] + 3, "cut", b)
    G.cyl(c, "steel rod socket", "z", (0, 0), 2.1, S[1] - 3.1, 3.1 + LF["SLIDER_SOCKET_SEAT"], "cut", b)
    G.prism(c, "slider clamp slit", [(-0.25, -0.05), (0.25, -0.05), (0.25, 5.7), (-0.25, 5.7)],
            S[1] - 3, S[1] + 2.3, "cut", b)
    G.cyl(c, "slider M3 screw", "x", (sy, S[1]), G.P("PIN_CLR"), xmin - 1, xmax - xmin + 2, "cut", b)
    G.prism(c, "slider M3 nut pocket", hexagon(sy, S[1], G.P("NUT_AF"), 30),
            xmin - 0.1, xmin + 2.25, "cut", b, axis="x")
    G.tag(c, "structure", "slider_L", b)

    rod_top = S[1] + LF["SLIDER_SOCKET_SEAT"]
    rod = G.cyl(c, "stainless push rod", "z", (0, 0), LF["ROD_D"], rod_top - ROD_LENGTH, ROD_LENGTH)
    G.tag(c, "gear", "steel_rod_L", rod)

COMPONENTS = [("base_L", build_base_L), ("prox_L", build_prox_L), ("dist_L", build_dist_L),
              ("coupler_L", build_coupler_L), ("drivelink_L", build_drivelink_L), ("slider_L", build_slider_L)]
