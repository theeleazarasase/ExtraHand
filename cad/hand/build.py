import itertools
"""extraHand v3 printed parts: same drive as v2, no drum. Palm + one bolt + wrist = frame; three motor pods slide onto it (CadQuery). Writes parts/*.step, parts/*.stl in the assembly pose (finger frame, finger straight).
Run: ~/miniforge3/envs/cadquery/bin/python build.py"""
import json, math, os, sys
import numpy as np, cadquery as cq
from manifold3d import CrossSection, JoinType
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import *
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "parts"); os.makedirs(OUT, exist_ok=True)

# ───────── 2D helpers (x, z) ─────────
def circ(c, r, n=72): return CrossSection([[(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n)) for i in range(n)]])
def hull(*s): return CrossSection.batch_hull(list(s))
def box2(x0, x1, z0, z1): return CrossSection([[(x0, z0), (x1, z0), (x1, z1), (x0, z1)]])
def off(s, d): return s.offset(d, JoinType.Round, 2.0, 64)
def smooth(s, r): return off(off(off(s, -r), 2 * r), -r)            # round both convex and concave corners
def place(s, deg, about, to):                                       # rotate about a local point, then move that point to `to`
    return s.translate((-about[0], -about[1])).rotate(deg).translate((float(to[0]), float(to[1])))
def ext(s, y0, y1, minarea=2.0):
    """Extrude an (x, z) section between y0 and y1."""
    s = s.simplify(0.01); out = None; polys = [np.array(p) for p in s.to_polygons()]
    area = lambda p: 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
    pos = [p for p in polys if area(p) > minarea]; neg = [p for p in polys if area(p) < -0.2]
    mk = lambda p: cq.Workplane("XZ", origin=(0, y0, 0)).polyline([tuple(map(float, v)) for v in p]).close().extrude(-(y1 - y0))
    for p in pos: out = mk(p) if out is None else out.union(mk(p))
    for p in neg: out = out.cut(mk(p))
    return out
def cyl(c, r, y0, y1): return cq.Workplane("XZ", origin=(0, y0, 0)).center(float(c[0]), float(c[1])).circle(r).extrude(-(y1 - y0))
def hexy(c, af, y0, y1, a=0): return cq.Workplane("XZ", origin=(0, y0, 0)).center(float(c[0]), float(c[1])).polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0))
def bx(x0, x1, y0, y1, z0, z1): return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))
def zcyl(x, y, r, z0, z1): return cq.Workplane("XY", origin=(x, y, z0)).circle(r).extrude(z1 - z0)

P2 = P1 + [0, LP]; Dp = P2 + pol(*D); K0 = P1 + pol(R_HORN, K_DEG); C0 = O + pol(R_HORN, K_DEG)
SW = list(np.arange(OPEN_DEG - 1.5, CLOSE_DEG + 1.6, 2.0))                   # sweep samples, a little past both ends

# ───────── sections ─────────
coup_s = hull(circ(B0W, 3.15), circ(Dp, 3.15))
link_s = hull(circ(C0, 5.6), circ(C0 + (K0 - C0) * .3, 3.6)) + hull(circ(C0 + (K0 - C0) * .2, 3.6), circ(C0 + (K0 - C0) * .85, 3.6)) + circ(K0 + .75 * (K0 - P1) / np.linalg.norm(K0 - P1), 5.8)      # eye is thicker on the side away from the joint pin
link_s = smooth(link_s, 1.0)
tong_s = smooth(circ(P1, 5.0) + hull(circ(P1 + [0.6, 0], 4.4), box2(31.2, 40.5, -4.5, -4.0)) + hull(circ(P1, 4.0), circ(B0W, 3.3)), .8)
def bow(p0, r0, p1, r1, b, n=14):                                    # smooth tapered link outline, back bowed outward by b
    p0, p1 = np.array(p0, float), np.array(p1, float)
    return hull(*[circ(p0 + (p1 - p0) * t + [b * math.sin(math.pi * t), 0], r0 + (r1 - r0) * t, 96) for t in np.linspace(0, 1, n)])
prox_o = bow(P1, 8.6, P2, 8.0, 0.9)
dt_s = smooth(hull(circ(P2, 5.6), circ(Dp, 3.8)) + hull(circ(P2, 5.4), circ(P2 + [0.4, 13], 6.2)), .8)
TIPR = 7.6
TA, TRA, TB, TRB = P2 + [0.2, 9.5], 8.0, P2 + [-1.7, LD - 5.9], 5.8
dist_o = hull(circ(TA, TRA, 180), circ(TB, TRB, 180))      # tapers on the back only; the palm face stays put

def in_prox(s, frame):                                               # union of a moving section, seen from the proximal link
    U = CrossSection()
    for a in SW:
        p = pose(a)
        if frame == "base": m = place(s, -a, P1, P1)
        elif frame == "dist": m = place(s, math.degrees(p["q"]), P2, P2)
        elif frame == "coup":
            b = P1 + rot(p["B0"] - P1, -p["th"]); d = P1 + rot(p["D"] - P1, -p["th"]); m = hull(circ(b, 3.15), circ(d, 3.15))
        elif frame == "link":
            c = P1 + rot(p["C"] - P1, -p["th"]); ang = math.degrees(math.atan2(*(K0 - c)[::-1]) - math.atan2(*(K0 - C0)[::-1])); m = place(s, ang, K0, K0)
        U = U + m
    return U
cav_t = off(in_prox(tong_s, "base") + in_prox(dt_s, "dist"), .45)
cav_c = off(in_prox(None, "coup") + circ(P1, 3.0) + circ(P2, 3.0), .5)
cav_l = off(in_prox(link_s, "link"), .5) + off(in_prox(circ(Dp, 3.9), "dist"), .45)      # drive link, and the boss that backs the coupler pin
# the cap block on the carrier that the proximal link must clear is below z = 2.4, so no cut is needed there
def opened(s, r=.65): return off(off(s, -r), r)

# ───────── pads (TPU 95A): a 2 mm seat in the link, crown 1.8 mm proud, two press pegs each ─────────
PADW, SEAT, CROWN, PEGY = 13.6, 2.0, 1.8, 0.0
ZPAD_P = (19.2, 30.0)
PEGZ_P, PEGZ_D, SENZ = (24.6,), (LP + 13.6, LP + 26.4), LP + 20.0     # pegs stand clear of the force sensor
TIPZ = P1Z + LP + LD - 5.9 + TRB                                       # top of the fingertip
def front(w, r, top, bot, x0=0, x1=90):                               # outline seen from the front (y, z), round at the top, extruded along x
    h = w / 2; k = r * (1 - math.sqrt(.5))
    return (cq.Workplane("YZ", origin=(x0, 0, 0)).moveTo(-h, bot).lineTo(-h, top - r).threePointArc((-h + k, top - k), (-h + r, top)).lineTo(h - r, top)
            .threePointArc((h - k, top - k), (h, top - r)).lineTo(h, bot).close().extrude(x1 - x0))
def pad_region(o, z0, z1):                                            # the slice of a link that the pad replaces
    return (o - o.translate((SEAT, 0))) ^ box2(0, BASE_R - 1, P1Z + z0, P1Z + z1)
def peg(z, grow, depth):                                              # horizontal peg hole along x, on the palm side
    return cq.Workplane("YZ", origin=(20, 0, 0)).center(PEGY, P1Z + z).circle(1.5 + grow).extrude(BASE_R - 7.0 + depth - 20)
def pad(o, z0, z1, pegs, tip=False):
    seat = pad_region(o, z0, z1); zc = P1Z + (z0 + z1) / 2
    crown = (o.translate((-CROWN, 0)) - o.translate((SEAT, 0))) ^ box2(0, BASE_R - 1, P1Z + z0 + .3, P1Z + z1 - .3)
    b = ext(smooth(crown + off(seat, -.1), .6), -PADW / 2, PADW / 2)
    dome = lambda d: cq.Workplane("XY", origin=(BASE_R - 9.9 + 26 + d, 0, P1Z + z0 - 5)).circle(26).extrude(z1 - z0 + 10)   # crowned across the width
    b = b.intersect(dome(0)); top, bot = P1Z + z1, P1Z + z0; rr = 6.2 if tip else 2.5
    b = b.intersect(front(PADW, rr, top, bot - 5))
    for k in range(4 if tip else 0):                                  # fingertip: nested arches like a fingerprint
        i = 1.3 + 1.6 * k; ring = front(PADW - 2 * i, max(rr - i, .6), top - i, bot - 5).cut(front(PADW - 2 * i - 1.4, max(rr - i - .7, .3), top - i - .7, bot - 6)); b = b.cut(ring.cut(dome(.7)))
    if not tip:
        z = bot + 1.7
        while z < top - 1.5: b = b.cut(bx(0, 60, -9, 9, z, z + .7).cut(dome(.7))); z += 1.6
    for z in pegs: b = b.union(peg(z, .06, 3.4).intersect(bx(BASE_R - 7.6, 60, -9, 9, 0, 200)))
    return b

RIB_Y, RIB_R, VALLEY = 5.0, 2.0, 1.6                                     # rib spacing / 2, rib nose radius, depth of the valley between the ribs
RIB_Z = (P1Z + LP + 13.0, P1Z + LP + 31.0)                              # ends of the rib center lines
def pad_rib():
    """Fingertip pad for V4T: same seat and pegs as pad_dist, but two upright ribs 10 mm apart touch the object, so it cannot spin about one point."""
    z0, z1 = LP + 11.5, LP + LD - 3.0; bot, top = P1Z + z0, P1Z + z1
    seat = pad_region(dist_o, z0, z1); base = (dist_o.translate((-(CROWN - VALLEY), 0)) - dist_o.translate((SEAT, 0))) ^ box2(0, BASE_R - 1, bot + .3, top - .3)
    b = ext(smooth(base + off(seat, -.1), .3), -PADW / 2, PADW / 2)
    a, c = (BASE_R - 7.5, RIB_Z[0]), (BASE_R - 7.35, RIB_Z[1])
    ln, tilt = math.dist(a, c), math.degrees(math.atan2(c[0] - a[0], c[1] - a[1])); r = RIB_R; e = r * math.sqrt(.5)
    nose = cq.Workplane("XZ").moveTo(0, -r).threePointArc((e, -e), (r, 0)).lineTo(r, ln).threePointArc((e, ln + e), (0, ln + r)).close().revolve(360, (0, 0, 0), (0, 1, 0))
    b = b.intersect(front(PADW, 6.2, top, bot - 5)); tip = dist()
    for s in (-1, 1):                                                 # the ribs run past the seat at the top and lie on the fingertip there, 0.1 mm clear of it
        rib = nose.rotate((0, 0, 0), (0, 1, 0), tilt).translate((a[0], s * RIB_Y, a[1])).cut(bx(BASE_R - 5.5, 60, -20, 20, 0, 200)).intersect(bx(0, 60, -20, 20, RIB_Z[0] - RIB_R + .3, RIB_Z[1] + RIB_R - .25))
        for t in ((-.1, 0, 0), (0, -s * .1, 0), (0, 0, -.1), (0, 0, .1)): rib = rib.cut(tip.translate(t))
        rib = cq.Workplane(obj=max(rib.solids().vals(), key=lambda v: v.Volume())); b = b.union(rib)
    for z in PEGZ_D: b = b.union(peg(z, .06, 3.4).intersect(bx(BASE_R - 7.6, 60, -9, 9, 0, 200)))
    return b

# ───────── proximal link: two clamshell halves, split at the tongue/link boundary ─────────
EDGE = 1.7
def soft(b, f, y):                                                    # soft shell edge that starts at 45 degrees on the print bed, then blends round into the side
    b = b.faces(f).edges().chamfer(EDGE)
    return b.newObject([e for e in b.edges().vals() if abs(e.Center().y - y) < 1e-3]).fillet(2.4)
YS = LINK[0] - .1                                                     # parting plane
def slot2(c, w, h):                                                    # slot with pointed 45 degree ends: prints without support
    x, z = c; a, b = w / 2, h / 2; return CrossSection([[(x - a, z - b + a), (x, z - b), (x + a, z - b + a), (x + a, z + b - a), (x, z + b), (x - a, z + b - a)]])
def prox():
    def layer(cav, y0, y1): return ext(opened(prox_o - cav), y0, y1)
    n = ext(prox_o, -W / 2, CHEEK_N[1])
    n = soft(n, "<Y", -W / 2 + EDGE)
    n = n.union(layer(cav_c, CHEEK_N[1], COUP[1] + .12)).union(layer(cav_t, COUP[1] + .12, YS))
    p = ext(prox_o, CHEEK_P[0], W / 2); p = soft(p, ">Y", W / 2 - EDGE)
    p = p.union(layer(cav_l, YS, CHEEK_P[0]))
    for c in (P1, P2):
        n = n.cut(cyl(c, BRG_S[0] / 2 + .02, CHEEK_N[1] - BRG_S[1], CHEEK_N[1] + .01)).cut(cyl(c, 1.1, -W, 0))
        p = p.cut(cyl(c, BRG_S[0] / 2 + .02, YS - 1, CHEEK_P[0] + BRG_S[1]))   # open to the parting face, so the bearing and pin go in
        p = p.cut(cyl(c, 1.1, 0, W))
    n = n.cut(cyl(K0, PIN_SNUG / 2, -8.15, 4)); p = p.cut(cyl(K0, PIN_SNUG / 2, 1, 8.15))
    p = p.cut(bx(BASE_R - 5.6, BASE_R - 4.0, 0, 4.4, P1Z + 19.5, P1Z + LP + 12))          # sensor tail groove on the parting face
    for c in SCREWS:                                                  # M2.5 x 14 socket head from +y, nut on -y (2.0 mm key, same as every other screw)
        c = P1 + c
        for q in (0, 1):
            t = cyl(c, 1.4, -W, W).union(cyl(c, 2.4, W / 2 - 3.6, W)).union(hexy(c, 5.05, -W, -W / 2 + 2.8))
            if q: p = p.cut(t)
            else: n = n.cut(t)
    pr = pad_region(prox_o, *ZPAD_P)                                # pad seat, two peg holes
    for q in ("n", "p"):
        h = n if q == "n" else p
        h = h.cut(ext(pr, -PADW / 2 - .1, PADW / 2 + .1))
        for z in PEGZ_P: h = h.cut(peg(z, .0, 4.2))
        if q == "n": n = h
        else: p = h
    return n, p
def back_flutes(b, o, z0, z1):                                        # three shallow flutes along the back of a link, ends feathered by staggered lengths
    band = hull(o, o.translate((2, 0))) - off(o, -.6)
    for y, dz in ((-3.6, 3.0), (0, 0), (3.6, 3.0)): b = b.cut(ext(band ^ box2(BASE_R + 3, 80, P1Z + z0 + dz, P1Z + z1 - dz), y - .8, y + .8, .3))
    return b
SCREWS = [np.array([5.2, 26.0]), np.array([-5.0, 15.6])]


# ───────── distal link: one piece ─────────
def in_dist(s):                                                       # proximal link outline seen from the distal link
    U = CrossSection()
    for a in SW: U = U + place(s, -math.degrees(pose(a)["q"]), P2, P2)
    return U
def dist():
    body = opened(dist_o - off(in_dist(prox_o), .45), .8)
    u = (TB - TA) / np.linalg.norm(TB - TA); n = np.array([u[1], -u[0]]); g = math.asin((TRA - TRB) / np.linalg.norm(TB - TA))   # true arcs and tangents, so the edge rounding is exact
    d1 = n * math.cos(g) + u * math.sin(g); d2 = -n * math.cos(g) + u * math.sin(g); q = lambda v: (float(v[0]), float(v[1]))
    b = cq.Workplane("XZ", origin=(0, -W / 2, 0)).moveTo(*q(TA + TRA * d1)).lineTo(*q(TB + TRB * d1)).threePointArc(q(TB + TRB * u), q(TB + TRB * d2)).lineTo(*q(TA + TRA * d2)).threePointArc(q(TA - TRA * u), q(TA + TRA * d1)).close().extrude(-W)
    tilt = math.degrees(math.atan2((TA[0] + TRA) - (TB[0] + TRB), TB[1] - TA[1]))
    back = cq.Workplane("XY", origin=(0, 0, -80)).circle(15).extrude(200).rotate((0, 0, 0), (0, 1, 0), -tilt).translate((TA[0] + TRA - .5 - 15, 0, TA[1])).union(bx(0, BASE_R + 3, -20, 20, 0, 200))    # crowned back, like a real fingertip
    b = b.intersect(front(W, 8.5, TIPZ + .01, 0)).edges().fillet(2.2)
    b = b.cut(ext(off(in_dist(prox_o), .45) ^ box2(0, 80, 0, P1Z + LP + 14), -W, W))
    b = b.union(ext(smooth(dt_s + (body ^ box2(0, 80, 0, P1Z + LP + 14)), .3), *TONGUE)).union(ext(circ(Dp, 3.9), TONGUE[1] - .01, 5.5)).intersect(back)
    U = CrossSection()                                                # coupler path seen from the fingertip
    for a in SW:
        p = pose(a); t = -(p["th"] + p["q"]); U = U + hull(circ(P2 + rot(p["B0"] - p["P2"], t), 3.15), circ(P2 + rot(p["D"] - p["P2"], t), 3.15))
    b = b.cut(ext(off(U, .45), COUP[0] - .25, TONGUE[0]))
    b = b.intersect(bx(0, 90, -W, W, P2[1] - 9, 200)); b = cq.Workplane(obj=max(b.solids().vals(), key=lambda v: v.Volume()))
    seat = (hull(dist_o, dist_o.translate((-2, 0))) - dist_o.translate((SEAT, 0))) ^ box2(0, BASE_R - 1, P1Z + LP + 11.5, P1Z + LP + LD - 3.0)     # cut runs past the surface, no film left
    b = b.cut(ext(seat, -PADW / 2 - .1, PADW / 2 + .1).intersect(front(PADW + .2, 6.3, P1Z + LP + LD - 2.9, 0)))
    for z in PEGZ_D: b = b.cut(peg(z, 0, 4.2))
    b = b.cut(cyl(P2, PIN_SNUG / 2, -W, W)).cut(cyl(Dp, PIN_SNUG / 2, -W, W))
    # force-sensor pocket (Ø7.6 film sensor) under the pad, tail slot to the back of the finger
    b = b.cut(cq.Workplane("YZ", origin=(20, 0, 0)).center(0, P1Z + SENZ).circle(4.1).extrude(BASE_R - 5.4 - 20))
    b = b.cut(bx(BASE_R - 5.6, BASE_R - 4.0, 2.7, 4.6, P1Z + LP + 5, P1Z + LP + 20))        # sensor tail runs inside, down to the joint
    return b

# ───────── carrier: one-piece servo drawer, prints on its +y face ─────────
SCR_PALM = [(21.0, -12.2), (39.0, -12.2)]
def carrier():
    x0, x1 = XS - SV["half"], XS + SV["half"]
    b = bx(x0, x1, SV["front"] - S0, 2.3, -57.0, -4.2)
    b = b.union(bx(10.5, 43.0, -16.7, 2.3, -8.3, -4.2).intersect(arm(-9, -4.2).union(bx(0, 43, -3.6, 2.3, -9, -4))))
    b = b.union(bx(35.2, 43.0, -16.7, -3.6, -9.4, -8.2).intersect(arm(-10, -4.2)))                              # floor under the outer palm nut
    b = b.union(bx(x0, x1, -15.5, 2.3, -57.0, -54.3)).union(bx(x0, x1, -16.9, -15.4, -57.0, -55.7))            # foot, with a ledge that the wrist rail holds down
    b = b.union(ext(tong_s, *TONGUE)).union(ext(hull(box2(29.5, 43.0, -8.3, -4.4), circ((37, -1), 3.6)), *TONGUE))
    # gusset behind the tongue, under the palm plate
    b = b.union(cq.Workplane("XY", origin=(0, 0, -57.0)).polyline([(x1 - 3, SV["front"] - S0), (x1, SV["front"] - S0), (x1, 2.3), (x1 - 3, 2.3)]).close().extrude(50))
    b = b.cut(bx(x0 - 1, x1 + 1, 1.0, 3.0, -55.75, -53.9))                                                      # groove for the other rail
    b = b.cut(cq.Workplane("YZ", origin=(24.6, 0, 0)).center(PODY, PODZ).circle(1.05).extrude(10))              # pod screw, M2.5 self-forms in PETG
    b = b.cut(zcyl(0, 0, 7.35, -9.2, 0))                                                                      # clears the palm screw boss
    b = b.cut(cyl(O, 10.9, -5, 5)).cut(bx(XS - 7.4, XS + 7.4, -5, SV['front'] - S0 + 1.4, -54.0, -26.9))   # horn hole; seat for the raised cover
    for sx in (-1, 1):
        for dz in (-8.3, -29.0):
            c = (XS + sx * 10.2, ZS + dz); b = b.cut(cyl(c, 1.15, -5, 5)).cut(cyl(c, 2.15, 1.0, 5))
    for z0, z1 in ((-50.5, -31.5),): b = b.cut(ext(smooth(box2(XS - 7, XS + 7, z0, z1), 3), -5, 5))      # window, also the grip to pull the drawer
    for x, y in SCR_PALM: b = b.cut(zcyl(x, y, 1.65, -10, 0))
    x, y = SCR_PALM[0]; b = b.cut(cq.Workplane("XY", origin=(x, y, -8.4)).polygon(6, 5.6 / math.cos(math.pi / 6)).extrude(2.5))      # inner nut: the servo keeps it in
    x, y = SCR_PALM[1]; b = b.cut(cq.Workplane("XY", origin=(x, y, -8.3)).polygon(6, 5.6 / math.cos(math.pi / 6)).extrude(2.55)).cut(bx(x, 41.2, y - 2.8, y + 2.8, -8.3, -5.75)).cut(bx(41, 50, y - 2.68, y + 2.68, -8.3, -5.75))      # outer nut snaps in from the end
    return b.cut(cyl(P1, PIN_SNUG / 2, -9, 9)).cut(cyl(B0W, PIN_SNUG / 2, -9, 9))

def _scallop():                                                       # path of the upper joint pin seen from the coupler, plus 0.4 mm air
    U = CrossSection(); u0 = Dp - B0W; a0 = math.atan2(u0[1], u0[0])
    for a in SW:
        p = pose(a); u = p["D"] - p["B0"]; t = a0 - math.atan2(u[1], u[0]); U = U + circ(B0W + rot(p["P2"] - p["B0"], t), 1.9)
    return U
def coupler(): return ext(coup_s - _scallop(), *COUP).cut(cyl(B0W, PIN_RUN / 2, -9, 9)).cut(cyl(Dp, PIN_RUN / 2, -9, 9))
def link():
    b = ext(link_s, *LINK)
    for c in (C0, K0): b = b.cut(cyl(c, BRG_L[0] / 2 + .02, LINK[0] - 1, LINK[1] + 1))
    return b

# ───────── body: palm, wrist, collar (hand frame); pod (finger frame) ─────────
def az(w, deg): return w.rotate((0, 0, 0), (0, 0, 1), deg)
def disc(c, r, z0, z1): return cq.Workplane("XY", origin=(c[0], c[1], z0)).circle(r).extrude(z1 - z0)
def xy(s2, z0, z1):                                                   # extrude an (x, y) section
    p = max(s2.simplify(.01).to_polygons(), key=len); return cq.Workplane("XY", origin=(0, 0, z0)).polyline([tuple(map(float, v)) for v in p]).close().extrude(z1 - z0)
PODY, PODZ = -0.175, -40.0
def arcs(cs, plane="XZ", o=(0, 0, 0)):                                # outline of a belt around circles (center, radius), listed counterclockwise: true lines and arcs
    n = len(cs); T = []
    for i in range(n):
        (a, ra), (b, rb) = cs[i], cs[(i + 1) % n]; a, b = np.array(a, float), np.array(b, float); d = b - a; L = np.linalg.norm(d); u = d / L; w = np.array([u[1], -u[0]]); g = math.asin((ra - rb) / L)
        m = w * math.cos(g) + u * math.sin(g); T.append((a + ra * m, b + rb * m, m))
    q = lambda v: (float(v[0]), float(v[1])); wp = cq.Workplane(plane, origin=o).moveTo(*q(T[0][0]))
    for i in range(n):
        c, rc = np.array(cs[(i + 1) % n][0], float), cs[(i + 1) % n][1]; m = T[i][2] + T[(i + 1) % n][2]
        if np.linalg.norm(m) < 1e-6: m = np.array([-T[i][2][1], T[i][2][0]])
        a0, a1 = [math.atan2(v[1], v[0]) for v in (T[i][2], T[(i + 1) % n][2])]; am = a0 + ((a1 - a0) % (2 * math.pi)) / 2
        wp = wp.lineTo(*q(T[i][1])).threePointArc(q(c + rc * np.array([math.cos(am), math.sin(am)])), q(T[(i + 1) % n][0]))
    return wp.close()
ARMC = [((36.0, -10.4), 7.4), ((7.0, -7.0), 9.5)]
def arm(z0, z1): return arcs(ARMC, "XY", (0, 0, z0)).extrude(z1 - z0)        # one palm blade, over its servo
def slots(nf): H = HANDS[nf]; return H["angles"], H["dx"]
def at(w, a, dx): return az(w.translate((dx, 0, 0)), a)                                                          # finger frame -> hand frame
def palm(nf):
    ang, dx = slots(nf); b = zcyl(0, 0, 13.0 + dx * .8, -4.2, 0)
    for a in ang: b = b.union(at(arcs(ARMC, "XY", (0, 0, -4.2)).extrude(4.2), a, dx))
    b = b.clean().faces(">Z").edges().chamfer(1.2)
    for a in ang: b = b.cut(at(bx(8.0, 70, -3.2, 6.1, -9, 1), a, dx))
    b = b.union(zcyl(0, 0, 7.0 + dx * .8, -8.6, -4)).union(zcyl(0, 0, 4.2 + dx * .75, -57.0, -8))                 # screw boss and spine
    for a in ang:
        for x, y in SCR_PALM: b = b.cut(at(zcyl(x, y, 1.65, -5, 1).union(zcyl(x, y, 3.05, -1.9, 1)), a, dx))
    return b.cut(zcyl(0, 0, 11.2, -1.6, 1)).cut(zcyl(0, 0, 2.15, -60, 0)).cut(zcyl(0, 0, 3.7, -5.6, 0))        # palm pad seat, M4x60 socket screw
ZW, RW = -66.0, 33.0
def wrist(nf):
    ang, dx = slots(nf); R = RW + dx
    b = (cq.Workplane("XZ").moveTo(0, ZW).lineTo(R - .8, ZW).lineTo(R, ZW + .8).lineTo(R, -62.9).lineTo(R - 1.4, -62.9).lineTo(R - 1.4, -60.4).lineTo(R - .3, -60.4)
         .threePointArc((R - .9, -58.6), (R - 2.2, -57.2)).lineTo(0, -57.2).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    b = b.union(zcyl(0, 0, 15.7, ZW - 4.5, ZW + .5))
    cav = zcyl(0, 0, R - 4.4, -60.0, -57).cut(zcyl(0, 0, 8.0 + dx * .4, -61, -56))                                    # room for the servo bus star
    for a in ang: cav = cav.cut(at(bx(6.0, 40, -18.6, 4.1, -61, -56), a, dx))
    b = b.cut(cav)
    rail = lambda y0, y1, l0, l1: bx(6.0, 29.0, y0, y1, -57.6, -54.1).union(bx(6.0, 29.0, l0, l1, -55.5, -54.1))
    for a in ang:                                                     # two rails per cartridge: it slides in from the side and cannot lift
        b = b.union(at(rail(2.55, 4.1, 1.2, 2.6).union(rail(-18.6, -17.1, -17.2, -15.7)), a, dx).intersect(zcyl(0, 0, R - 2.4, -58, -50)))
    for i in range(4):
        t = math.radians(ang[0] + HANDS[nf]["m6"] - (90 if nf == 3 else 0) + 90 * i); x, y = 25 * math.cos(t), 25 * math.sin(t)
        b = b.cut(zcyl(x, y, 3.3, -80, -50)).cut(cq.Workplane("XY", origin=(x, y, -62.4)).polygon(6, 10.2 / math.cos(math.pi / 6)).extrude(5.4))
    b = b.cut(zcyl(0, 0, 2.15, -80, -50)).cut(cq.Workplane("XY", origin=(0, 0, -71)).polygon(6, 7.1 / math.cos(math.pi / 6)).extrude(8.6))   # M4 nut from below
    for a in ang: b = b.cut(at(bx(6.2, 16.2, -21.0, -8.6, -60.3, -50), a, dx))                                      # way in from behind each motor
    b = b.cut(zcyl(0, 0, 19.0, -60.3, -50).cut(zcyl(0, 0, 11.5, -61, -49)))                                       # cable groove, open from above: lay the cable in, then slide the cartridge over it
    ex = ang[0] + HANDS[nf]["exit"]                                   # way out: down through the floor, then along the bottom face under the collar
    b = b.cut(az(bx(15.9, 22.0, -4.6, 4.6, -67, -57.2).union(bx(15.9, 60, -4.6, 4.6, -67, -62.9)).union(bx(27, 30, -8.6, -6.6, -70, -50)).union(bx(27, 30, 6.6, 8.6, -70, -50)), ex))
    return cq.Workplane(obj=max(b.solids().vals(), key=lambda v: v.Volume()))      # side slots: cable tie
def collar(nf): R = RW + slots(nf)[1]; return cq.Workplane("XY", origin=(0, 0, -62.8)).circle(R + .6).circle(R - 1.25).extrude(2.3).edges().chamfer(.35)
# pod: one-piece motor housing, faceted. Slides on from outside, one M2.5 screw at one end, a snap at the other
POD_P = [(9.0, -1.6), (27.5, -1.6), (34.8, -12.5), (34.8, -23.0), (32.4, -53.5), (27.5, -59.0), (9.0, -59.0), (2.0, -51.0), (2.0, -9.0)]
POD_O = CrossSection([POD_P[::-1]])
YA = -18.5                                                 # end face, and where the palm arm starts
def on_face(a, b, y, lift=0.):                                        # work plane on the pod facet from corner a to corner b: local x runs along +y, normal points out
    a, b = np.array(a), np.array(b); u = (b - a) / np.linalg.norm(b - a); n = np.array([-u[1], u[0]]); m = (a + b) / 2 + n * lift; return cq.Workplane(cq.Plane(origin=(m[0], y, m[1]), xDir=(0, 1, 0), normal=(n[0], 0, n[1])))
def inset(P, d):                                                      # move every side of a polygon in by d, same number of corners
    P = np.array(P); n = len(P); c = P.mean(0); L = []
    for i in range(n): a, b = P[i], P[(i + 1) % n]; u = (b - a) / np.linalg.norm(b - a); m = np.array([-u[1], u[0]]); m = m if m @ (c - a) > 0 else -m; L.append((m, m @ a + d))
    return [tuple(np.linalg.solve(np.array([L[i - 1][0], L[i][0]]), [L[i - 1][1], L[i][1]])) for i in range(n)]
def facet(P, y0, y1, d, y2):                                          # prism with a broad chamfer on its end face
    w = lambda Q, y: cq.Wire.makePolygon([cq.Vector(float(a), y, float(c)) for a, c in Q], close=True)
    return cq.Workplane(obj=cq.Solid.makeLoft([w(inset(P, d), y0), w(P, y1)], True)).union(cq.Workplane("XZ", origin=(0, y1, 0)).polyline([tuple(map(float, q)) for q in P]).close().extrude(-(y2 - y1)))
def pod():
    b = facet(POD_P, YE, YE + 5.5, 5.0, 2.3)
    # louvers on the outer face: each slot sits under a raised hood; the hoods are the ridges the fingers feel
    fx = lambda z: 34.8 - (z + 23.0) / (53.5 - 23.0) * -2.4 if z < -23 else 34.8
    LZ = [-17.6 - 5.6 * k for k in range(6)]; Y0, Y1 = -38.0, -6.5
    for z in LZ:
        x = fx(z); b = b.union(cq.Workplane("XZ", origin=(0, Y0, 0)).polyline([(x - 1.6, z + 2.3), (x + 1.25, z + .1), (x + 1.25, z - .75), (x - 1.6, z - .75)]).close().extrude(-(Y1 - Y0)).edges(">X and |Z").chamfer(1.1))
    # ridges across the pull direction on the end face
    for k in range(5): x = 11.6 + 3.5 * k; b = b.union(cq.Workplane("XY", origin=(0, 0, -51.0)).polyline([(x - 1.35, YE + .1), (x - .45, YE - 1.1), (x + .45, YE - 1.1), (x + 1.35, YE + .1)]).close().extrude(20.4).edges("<Y and |X").chamfer(.6))
    b = b.cut(bx(-30, 3.45, -80, 20, -90, 20)).cut(bx(0, 60, YA, 20, -9.7, 20))
    b = b.cut(bx(0, 29.8, -38.4, 5, -54.35, -31.0)).cut(bx(0, 29.8, -34.9, 5, -31.1, -8.2))                          # servo
    b = b.cut(facet(inset(POD_P, 1.7), YE + 2.2, YE + 7.2, 5.0, -38.0).intersect(bx(0, 60, -60, -37, -57.3, -29.5)))      # plug and wire space
    b = b.cut(bx(0, 14.0, -46.4, -37.0, -56.9, -36.6)).cut(bx(0, 7.0, -39.5, YA + 1, -57.2, -54))                     # open toward the wrist, so the housing slides off with both cables still plugged in
    b = b.cut(bx(29, 31.6, -35.5, -16.0, -52.0, -12.0))                                                            # air channel between motor and louvers
    b = b.cut(bx(0, 29.8, YA - .45, 5, -70, -54)).cut(bx(6.5, 24.0, -39.5, YA + 1, -57.2, -54))                      # carrier foot; wire path under the servo
    b = b.cut(zcyl(0, 0, 33.8, -80, -56.9)).cut(zcyl(-HANDS[4]["dx"], 0, 37.8, -80, -56.9))                      # clears either wrist
    b = b.cut(bx(0, 22.0, -38.3, -36.8, -28.6, -13.4))                                                             # slot behind the snap arm
    lug = cq.Workplane("XY", origin=(0, 0, -27.0)).polyline([(3.45, -36.8), (4.95, -36.8), (4.95, -34.9), (4.3, -34.9), (4.3, -34.3), (3.8, -33.9), (3.45, -34.3)]).close().extrude(12)
    b = b.cut(bx(0, 4.3, -36.8, -34.8, -31, -8)).union(lug).cut(bx(0, 22.0, -36.9, -34.8, -28.6, -27.0)).cut(bx(0, 22.0, -36.9, -34.8, -15.0, -13.4))
    b = b.cut(cq.Workplane("YZ", origin=(28, 0, 0)).center(PODY, PODZ).circle(1.4).extrude(20)).cut(cq.Workplane("YZ", origin=(31.4, 0, 0)).center(PODY, PODZ).circle(2.4).extrude(20))
    for z in LZ:                                                      # slots, open downward under each hood; ends stop short of the screw and the end wall
        x = fx(z); b = b.cut(cq.Workplane("XZ", origin=(0, -36.0, 0)).polyline([(28.0, z + .9), (x - .3, z - .75), (x + 3, z - .75), (x + 3, z - 2.7), (x - .3, z - 2.7), (28.0, z - 1.2)]).close().extrude(-27.0))
    for k in range(3): b = b.cut(cq.Workplane("XZ", origin=(0, -36.0 + 5.6 * k, 0)).center(18.0, 0).rect(11.0, 40).extrude(-2.3).intersect(bx(0, 40, -60, 0, -8.6, 5)))       # warm air leaves through the top
    b = b.cut(cq.Workplane("XZ", origin=(0, YE - 1, 0)).center(*map(float, O)).transformed(rotate=(0, 0, 30)).polygon(6, 18.6 / math.cos(math.pi / 6)).extrude(-2.5)).cut(cyl(O, 1.1, YE - 1, YE + 4.5))                 # seat of the motor badge
    b = b.cut(on_face(POD_P[1], POD_P[2], -30.3).text("extraHand", 4.3, -.5, font="Helvetica Neue", kind="bold"))
    return cq.Workplane(obj=max(b.solids().vals(), key=lambda v: v.Volume()))
def ext_yz(pts, x0, x1): return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)
def badge(n):                                                         # silver hex motor badge; the dots are the servo's bus ID
    hx = lambda af, y0, y1: cq.Workplane("XZ", origin=(0, y0, 0)).transformed(rotate=(0, 0, 30)).polygon(6, af / math.cos(math.pi / 6)).extrude(-(y1 - y0))
    b = hx(18.3, -1.0, 1.4).faces("<Y").edges().chamfer(.6)
    b = b.cut(hx(14.6, -2, -.6).cut(hx(13.2, -3, 0))).cut(cq.Workplane("XZ", origin=(0, -.3, 0)).slot2D(8.0, 1.7, 30).extrude(2))
    for k in range(n): t = math.radians(120 + (k - (n - 1) / 2) * 26); b = b.cut(cyl((4.6 * math.cos(t), 4.6 * math.sin(t)), .75, -2, -.4))
    return b.union(cyl((0, 0), 1.13, 1.3, 4.2))
def coupon():                                                         # fit coupon: bearing seats and pin holes in 0.05 mm steps, to pick the sizes this printer really makes
    b = bx(0, 92, 0, 44, 0, 5.0).edges("|Z").chamfer(2)
    for i in range(6):
        d = -.10 + .05 * i; x = 9 + 14.6 * i
        b = b.cut(zcyl(x, 35, 3 + d / 2, 2.5, 9)).cut(zcyl(x, 35, 1.6, -1, 9)).cut(zcyl(x, 22.5, 4 + d / 2, 2.0, 9)).cut(zcyl(x, 22.5, 1.6, -1, 9)).cut(zcyl(x, 12, (2.9 + .05 * i) / 2, -1, 9))
        for k in range(i + 1): b = b.cut(zcyl(x - 5 + 2 * k, 4, .6, 4.2, 9))                     # dots: step number
    return b
def dock(lid=False):                                                  # controller dock: takes the Waveshare Bus Servo Adapter (A) (42 x 33, holes 37 x 28) or, later, the ESP32 servo driver (65 x 30, holes 58 x 23)
    L, Wd, HH = 104.0, 56.0, 26.0; oct8 = lambda i: [(-L / 2 + 10, -Wd / 2 + i), (L / 2 - 10, -Wd / 2 + i), (L / 2 - i, -Wd / 2 + 10), (L / 2 - i, Wd / 2 - 10), (L / 2 - 10, Wd / 2 - i), (-L / 2 + 10, Wd / 2 - i), (-L / 2 + i, Wd / 2 - 10), (-L / 2 + i, -Wd / 2 + 10)]
    pr = lambda i, z0, z1: cq.Workplane("XY", origin=(0, 0, z0)).polyline(oct8(i)).close().extrude(z1 - z0)
    bc = -14.0                                                        # board center; the switch sits at the other end
    if lid:
        b = pr(0, HH, HH + 6.0).faces(">Z").edges().chamfer(4.0).cut(pr(2.2, HH - 1, HH + 3.4)).union(pr(2.6, HH - 2.6, HH + 3.6).cut(pr(4.2, HH - 4, HH + 3.4)))
        for k in range(7): x = bc - 19.5 + 6.5 * k; b = b.union(cq.Workplane("XZ", origin=(0, -15, 0)).polyline([(x - 2.4, HH + 5.9), (x - .2, HH + 7.0), (x + .7, HH + 7.0), (x + .7, HH + 5.9)]).close().extrude(-30)).cut(cq.Workplane("XZ", origin=(0, -13.5, 0)).polyline([(x + .7, HH + 9), (x + 2.9, HH + 9), (x + 1.3, HH + 2), (x - .9, HH + 2)]).close().extrude(-27))
        for sx, sy in itertools.product((-1, 1), (-1, 1)): b = b.union(zcyl(sx * 43.5, sy * 19.5, 4.2, HH - 2.6, HH + 3.6).intersect(pr(2.6, HH - 3, HH + 4)))      # boss that stands on the dock post and carries the screw head
        for sx, sy in itertools.product((-1, 1), (-1, 1)): b = b.cut(zcyl(sx * 43.5, sy * 19.5, 1.4, 0, 60)).cut(zcyl(sx * 43.5, sy * 19.5, 2.6, HH + 2.0, 60))      # M2.5 x 12
        return b.cut(bx(29.6, 42.8, -9.8, 9.8, 0, 60))                  # rocker switch, 13 x 19.5 cutout
    b = pr(0, 0, HH).faces("<Z").edges().chamfer(1.6).cut(pr(2.4, 2.4, HH + 1))
    for sx, sy in itertools.product((-1, 1), (-1, 1)): b = b.union(zcyl(sx * 43.5, sy * 19.5, 3.0, 2, HH - 2.8)).cut(zcyl(sx * 43.5, sy * 19.5, 1.05, 8, HH + 1))
    for hx, hy, d in ((37.0, 28.0, 2.05), (58.0, 23.0, 2.25)):
        for sx in (-1, 1):
            for sy in (-1, 1): b = b.union(zcyl(bc + sx * hx / 2, sy * hy / 2, 2.9, 2.0, 7.0)).cut(zcyl(bc + sx * hx / 2, sy * hy / 2, d / 2, 2.6, 8))
    b = b.cut(bx(-60, -40, -13, 13, 7.5, HH - 3.0)).cut(bx(bc - 20, bc + 20, 20, 40, 7.5, HH - 3.0)).cut(bx(bc - 20, bc + 20, -40, -20, 7.5, HH - 3.0)).cut(bx(40, 60, -14, -7, 8, 14)).cut(bx(40, 60, 7, 14, 8, 14))      # plugs on three sides, power leads at the switch end
    for x in (-26, 26): b = b.cut(zcyl(x, 0, 2.3, -1, 9))
    return b
def palm_pad():
    b = cq.Workplane("XY", origin=(0, 0, -1.6)).circle(11.0).extrude(3.0).faces(">Z").edges().fillet(1.2)
    for k in range(5): b = b.cut(cq.Workplane("XY", origin=(0, 0, .8)).circle(9.2 - 1.8 * k).circle(8.5 - 1.8 * k).extrude(2))
    return b
def servo():                                                          # measured STS3215 with its driven horn; the rear idler horn is removed
    src = os.path.expanduser("~/Downloads/SO-ARM101-follower-print/SO-ARM100/STEP/SO100/STS3215_03a.step")
    if not os.path.exists(src): return cq.importers.importStep(os.path.join(os.path.dirname(os.path.abspath(__file__)), "parts", "servo.step"))      # already placed
    w = cq.importers.importStep(src)
    w = w.cut(cq.Workplane("XY", origin=(12.5, 0, -25)).circle(10.6).extrude(25 - 15.95))
    # cyclic turn: servo x -> z (up), y -> x (radial), z (horn side) -> y
    return w.translate((-12.5, 0, 0)).rotate((0, 0, 0), (1, 1, 1), 240).translate((XS, -S0, ZS))
def cap():                                                            # metal-look pivot cap: stepped ring and coin slot, presses into the punch hole of a cheek
    b = cq.Workplane("XZ", origin=(0, 0, 0)).circle(5.2).extrude(.9).faces("<Y").edges().chamfer(.35)
    b = b.cut(cq.Workplane("XZ", origin=(0, -.5, 0)).circle(4.0).circle(3.3).extrude(1)).cut(cq.Workplane("XZ", origin=(0, -.35, 0)).slot2D(5.6, 1.3, 35).extrude(1))
    return b.union(cq.Workplane("XZ", origin=(0, .28, 0)).circle(1.13).extrude(.4))   # outer face toward -y, seat at y = 0

PARTS = dict(coupler=coupler, link=link, carrier=carrier, prox=prox, dist=dist, palm3=lambda: palm(3), palm4=lambda: palm(4), wrist3=lambda: wrist(3), wrist4=lambda: wrist(4), collar3=lambda: collar(3), collar4=lambda: collar(4), pod=pod, coupon=coupon, dock=dock, dock_lid=lambda: dock(True), badge1=lambda: badge(1), badge2=lambda: badge(2), badge3=lambda: badge(3), badge4=lambda: badge(4),
             palm_pad=palm_pad, pad_prox=lambda: pad(prox_o, *ZPAD_P, PEGZ_P), pad_dist=lambda: pad(dist_o, LP + 11.5, LP + LD - 3.0, PEGZ_D, True), pad_rib=pad_rib, servo=servo, cap=cap)
def write(names):
    for n in names:
        r = PARTS[n](); r = r if isinstance(r, tuple) else (r,)
        for i, x in enumerate(r):
            nm = n + ("_np"[i + 1] if len(r) > 1 else ""); v = x.val() if x.solids().size() == 1 else x.combine().val()
            nm = n + ("_n", "_p")[i] if len(r) > 1 else n
            b = v.BoundingBox(); print(f"{nm:12} valid {v.isValid()} solids {x.solids().size()} vol {v.Volume()/1000:.2f} cm3 ", [round(q, 1) for q in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)], flush=True)
            cq.exporters.export(x, os.path.join(OUT, nm + ".step")); cq.exporters.export(x, os.path.join(OUT, nm + ".stl"), tolerance=.03, angularTolerance=.12)
if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] != "sections": write(sys.argv[1:]); sys.exit()
if __name__ == "__main__":
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 8))
    def draw(a, s, **k):
        for p in s.to_polygons(): p = np.vstack([p, p[:1]]); a.plot(p[:, 0], p[:, 1], **k)
    for a, cav, nm in zip(ax, (cav_c, cav_t, cav_l), ("coupler layer", "tongue layer", "link layer")):
        draw(a, prox_o, color="k"); draw(a, opened(prox_o - cav), color="tab:green", lw=2); draw(a, cav, color="tab:red", lw=.7)
        for c in SCREWS: draw(a, circ(P1 + c, 1.65), color="b"); draw(a, circ(P1 + c, 2.95), color="b", lw=.5)
        draw(a, circ(K0, 1.5), color="m"); draw(a, circ(P1, 1.5), color="m"); a.set_aspect("equal"); a.set_title(nm); a.set_ylim(0, 70); a.set_xlim(15, 55); a.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(os.path.join(HERE, "renders", "sections.png"), dpi=70)
    print("LINK_L", LINK_L, "K_DEG", K_DEG, "COUP_L", COUP_L)
    for a in (-20, 0, 30, 60, 85): print(a, round(math.degrees(pose(a)["q"]), 2))
