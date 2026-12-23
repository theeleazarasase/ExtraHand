"""
L3 cartridge: push-pull drive for the linkage fingers (extrahand_linkfinger.py). Three XL330s, swivels keyed at 0
(as A3), on the same palm interface as A6 / A4 / A3 / A1.

Per finger (station frame: x radial out from the swivel axis, y tangential, z up; the finger's push rod comes down
the swivel axis x = y = 0):
  servo     an XL330 lying on its side, horn axis along +x, horn face at x = -3; the body points toward the palm
            centre. The three servos cross at the centre, so they sit at three heights (LEVELS), one per finger.
  crank     a printed disc on the horn with a printed Ø3 pin at 5.5 mm radius
  pusher    one printed part: a clamp block on the finger's rod (top), a 4 x 4 column, and a yoke block whose slot
            takes the crank pin (scotch yoke: pusher height = 5.5 sin(phi); +/-40 deg gives the finger's 7.1 mm).
            The clamp is one M3 x 16 screw across a slit, tightened through the palm's coupler window.
  cradle    two side walls the servo screws to (the XL330's own M2 screws), plates with a guide box round the yoke
            and a square hole that guides the column; brackets tie each cradle to the frame post beside it.
Built as one hand-frame cage (structure) plus one "station:k" drive component per finger (moving parts and the
servo), because the three fingers' drives sit at different heights.
"""
import math

L3 = dict(
    LEVELS=(-40.6, -61.6, -82.6),  # servo horn axis height for finger 0, 1, 2
    XF=-3.0,                       # horn face (x)
    R=5.5, PHI0=40.0,              # crank radius, crank angle with the finger straight (deg)
    DISK_D=15.0, DISK_T=2.0, PIN=3.0, PIN_SLOT=3.4,
    BLOCK=(-11.4, 2.0, -5.0, 7.0, 7.0),   # clamp block x0, x1, y0, y1, height
    SCREW=(3.2, 4.8),              # clamp screw y, and height above the block bottom
    COL=(-0.8, 3.2, -2.0, 2.0),    # column x0, x1, y0, y1
    YOKE=(-0.8, 3.6, -2.0, 8.5, 8.0),     # yoke block x0, x1, y0, y1, height
)

class _Lazy:
    """extrahand_geometry and extrahand_linkfinger import this module; look them up at call time."""
    def __init__(self, mod): self.mod = mod
    def __getattr__(self, n):
        import importlib; return getattr(importlib.import_module(self.mod), n)
geo, lf = _Lazy("extrahand_geometry"), _Lazy("extrahand_linkfinger")

def rect(x0, x1, y0, y1): return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

def rod_end_z(G):
    """Bottom of the finger's push rod with the finger straight."""
    return -(G.P("PLATE_T") + 0.5 + G.P("GEAR_W")) - lf.LF["ROD_TAIL"]

def phi_of(dS):
    """Crank angle (rad) for a pusher (and rod) displacement dS from the straight-finger position."""
    s = math.sin(math.radians(L3["PHI0"])) + dS / L3["R"]
    return math.asin(max(-1.0, min(1.0, s)))

def build_cage_L3(G, c):
    """The common frame + swivel lock keys + a cradle and guide box per finger."""
    P = G.P; br = P("BASE_R"); body = geo._frame(G, c); geo._lock_keys(G, c, body)
    xc0, xc1, yc0, yc1 = L3["COL"]
    for k, a in enumerate(G.angles):
        zk = L3["LEVELS"][k]; th = lambda pts: geo.to_hand(pts, a, br)
        z_lo = P("Z_FLOOR") + P("FLOOR_T") - 0.5 if k == len(G.angles) - 1 else zk - 10
        parts = [G.prism(c, f"L3 cradle wall -y {k}", th(rect(-39, -3, -12, -10)), z_lo, zk + 10),
                 G.prism(c, f"L3 cradle wall +y {k}", th(rect(-39, -3, 16, 18)), z_lo, zk + 10)]
        for nm, z0, z1 in (("top", zk + 10, zk + 11.5), ("floor", zk - 11.5, zk - 10)):
            parts.append(G.prism(c, f"L3 {nm} plate {k}", th(rect(-16, -3, -12, 18)), z0, z1))
            parts.append(G.prism(c, f"L3 {nm} guide plate {k}", th(rect(-3.5, 3.8, -3.8, 10.0)), z0, z1))
            parts.append(G.prism(c, f"L3 {nm} bracket {k}", th(rect(-12, -6, 16, 26)), z0 - (0 if nm == "top" else 0), z1))
        parts.append(G.prism(c, f"L3 guide wall -y {k}", th(rect(-0.6, 3.8, -3.8, -2.3)), zk - 11.5, zk + 11.5))
        parts.append(G.prism(c, f"L3 guide wall +y {k}", th(rect(-0.6, 3.8, 8.8, 10.0)), zk - 11.5, zk + 11.5))
        G.join(c, body, parts, f"L3 cradle {k} join")
        G.prism(c, f"L3 column guide hole {k}", th(rect(xc0 - 0.2, xc1 + 0.2, yc0 - 0.2, yc1 + 0.2)), zk + 9, zk + 12.5, "cut", body)
    geo._frame_finish(G, c, body)

def build_drive_L3(G, c, k):
    """Finger k's servo, crank disc + pin, and pusher, in the station frame, finger straight."""
    zk = L3["LEVELS"][k]; R = L3["R"]; ph = math.radians(L3["PHI0"]); xf = L3["XF"]
    G.tag(c, "module", "servo_L3", G.prism(c, f"XL330 push-pull servo {k} (envelope)", rect(-37, xf, -10, 16), zk - 10, zk + 10))
    disk = G.cyl(c, f"crank disc {k}", "x", (0, zk), f"{L3['DISK_D']} mm", f"{xf} mm", f"{L3['DISK_T']} mm")
    G.cyl(c, f"crank pin {k} (printed)", "x", (R * math.cos(ph), zk + R * math.sin(ph)), f"{L3['PIN']} mm",
          f"{xf + L3['DISK_T'] - 0.1} mm", "3.7 mm", "join", disk)
    G.tag(c, "gear", "crank_L3", disk)
    # pusher
    bx0, bx1, by0, by1, bh = L3["BLOCK"]; zb = rod_end_z(G) - 0.5; sy, sz = L3["SCREW"]
    yx0, yx1, yy0, yy1, yh = L3["YOKE"]; zy = zk + R * math.sin(ph); cx0, cx1, cy0, cy1 = L3["COL"]
    p = G.prism(c, f"pusher clamp block {k}", rect(bx0, bx1, by0, by1), zb, zb + bh)
    G.prism(c, f"pusher column {k}", rect(cx0, cx1, cy0, cy1), zy + yh / 2 - 0.5, zb + 0.5, "join", p)
    G.prism(c, f"pusher yoke {k}", rect(yx0, yx1, yy0, yy1), zy - yh / 2, zy + yh / 2, "join", p)
    G.prism(c, f"pusher yoke slot {k}", [(yx0 - 1, 2.0), (2.8, 2.0), (2.8, 7.2), (yx0 - 1, 7.2)],
            zy - L3["PIN_SLOT"] / 2, zy + L3["PIN_SLOT"] / 2, "cut", p)
    G.prism(c, f"pusher clamp slit {k}", rect(-0.3, 0.3, by0 - 1, by1 + 1), zb + 1.5, zb + bh + 1, "cut", p)
    G.cyl(c, f"pusher rod socket {k}", "z", (0, 0), "2.2 mm", f"{zb + 0.5} mm", f"{bh} mm", "cut", p)
    G.cyl(c, f"pusher clamp screw hole {k}", "x", (sy, zb + sz), "PIN_CLR", f"{bx0 - 1} mm", f"{bx1 - bx0 + 2} mm", "cut", p)
    G.prism(c, f"pusher clamp nut pocket {k}", geo.hexagon(sy, zb + sz, G.P("NUT_AF"), 90), bx0 - 1, bx0 + 2.4, "cut", p, axis="x")
    G.tag(c, "structure", "pusher_L3", p)

def components():
    out = [("cage_L3", "hand", build_cage_L3, "L3")]
    for k in range(3):
        out.append((f"drive_L3_{k}", f"station:{k}", (lambda kk: (lambda G, c: build_drive_L3(G, c, kk)))(k), "L3"))
    return out
