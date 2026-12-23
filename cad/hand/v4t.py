"""extraHand V4T: the V2 / V3 cartridge, four times, with a fifth motor that rocks one opposite pair about the palm axis (+-5 deg in use, +-5.8 at the stops).
Pair A (slots at 0, 180) rides on the silver cradle, pair B (90, 270) on the graphite frame. Units mm, hand frame, z = 0 at the palm face.
Fixed:   palm_b (blade + tube) - floor_b - shell - plate5 - tail          Moving: palm_a (blade + shaft) - base_a - keeper - horn5
Run: ~/miniforge3/envs/cadquery/bin/python v4t.py [names]      writes parts4t/"""
from build import *
import build as _b
P4 = os.path.join(HERE, "parts4t"); os.makedirs(P4, exist_ok=True)
DX, A_, B_ = 5.5, (0.0, 180.0), (90.0, 270.0); SWING, STOP = 5.0, 5.8
S0A = -68.0; S1A = S0A + 90.0 - STOP                                   # every floor segment spans S0A..S1A about its slot; the gap left over is the stop angle
ZF, ZFB, ZH0, ZH1, ZSH, ZB0, ZB1 = -57.2, -62.8, -63.2, -67.6, -68.1, -69.2, -76.2        # floor top, floor_b bottom, hub top / bottom, shell top, 6806 bearing top / bottom
ZHORN = -79.0; ZPL = ZHORN - 2.8; ZT = -133.0; RF = 36.5                       # horn face of motor 5, motor mounting face, end of the hand, floor radius
PHI = 90.0                                                                    # motor 5: direction its body points from the shaft
COLS = [(sx * 29.0, sy * 19.0) for sx in (-1, 1) for sy in (-1, 1)]             # four M3 screws that hold the whole drive unit (motor frame)
FSCR = ((24.8, -1.2), (32.4, -1.2))                                           # floor_b to shell: placed so a driver reaches them past the palm blade
HOLE = (29.5, 43.5)                                                           # cable from motor 5 up into the hand: radius, angle
def ringz(ro, ri, z0, z1): return zcyl(0, 0, ro, z0, z1).cut(zcyl(0, 0, ri, z0 - 1, z1 + 1))
def wedge(a0, a1, z0, z1, r=80):
    n = max(2, int((a1 - a0) / 15) + 1); p = [(0, 0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(p).close().extrude(z1 - z0)
def seg(ro, ri, a, z0, z1, g=0.): return ringz(ro, ri, z0, z1).intersect(wedge(a + S0A + g, a + S1A - g, z0, z1))
def one(b): return cq.Workplane(obj=max(b.solids().vals(), key=lambda v: v.Volume()))
def hexz(x, y, af, z0, z1, rot=0): return cq.Workplane("XY", origin=(x, y, z0)).transformed(rotate=(0, 0, rot)).polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0)
def cone(x, y, r0, r1, z0, z1): return cq.Workplane(obj=cq.Solid.makeCone(r0, r1, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1)))
f = lambda w, a: at(w, a, DX)                                                  # finger frame -> hand
R45 = [(6.3 * sx, 6.3 * sy) for sx in (-1, 1) for sy in (-1, 1)]
LINKSLOT = (8.0, 70, -3.2, 6.1, -9, 6)
def screws_top(b, a):
    for x, y in SCR_PALM: b = b.cut(f(zcyl(x, y, 1.65, -5, 9).union(zcyl(x, y, 3.05, -1.9, 9)), a))
    return b
def palm_b():
    b = zcyl(0, 0, 13.4, -4.2, 0); q = arm(-4.2, 0).faces(">Z").edges().chamfer(1.2)
    for a in B_: b = b.union(f(q, a))
    for a in B_: b = b.cut(f(bx(*LINKSLOT), a))
    b = b.cut(zcyl(0, 0, 15.6, -.2, 1)).union(zcyl(0, 0, 9.6, ZF, -4.0))
    for x, y in R45: b = b.union(zcyl(x, y, 2.9, ZF, -46)).union(cone(x, y, 2.9, .5, -46, -41).intersect(zcyl(0, 0, 13, -47, -40)))
    b = b.cut(zcyl(0, 0, 6.4, -70, 1)).cut(zcyl(0, 0, 9.04, -4.2, 1)).cut(cone(0, 0, 7.9, 6.4, -5.7, -4.2).union(zcyl(0, 0, 7.9, -4.3, -4)))     # 6701 bearing seat, 12 x 18 x 4
    for x, y in R45: b = b.cut(zcyl(x, y, 1.3, ZF - 1, ZF + 11))                  # M3 x 16 countersunk forms its own thread
    for a in B_:
        b = screws_top(b, a)
        for x, y in FSCR: b = b.cut(az(zcyl(x, y, 3.1, -9, 3), a))                 # head and driver pass here
    return one(b)
def palm_a():
    in_a = arcs([((36.0, -10.4), 7.4), ((9.0, -7.0), 8.2)], "XY", (0, 0, -4.2)).extrude(4.2).faces(">Z").edges().chamfer(1.2); lo = None
    for a in A_:
        q = f(in_a, a); lo = q if lo is None else lo.union(q)
    lo = lo.cut(zcyl(0, 0, 15.4, -5, .2))
    up = zcyl(0, 0, 13.0, .2, 3.8).faces(">Z").edges().chamfer(1.0); q = arcs([((11.4, -9.0), 6.4), ((2.0, -4.6), 7.4)], "XY", (0, 0, -.8)).extrude(4.6).faces(">Z").edges().chamfer(1.6)
    for a in A_: up = up.union(f(q, a))
    up = up.cut(zcyl(0, 0, 15.4, -5, .2))
    b = lo.union(up)
    for a in A_: b = b.cut(f(bx(*LINKSLOT), a))
    b = b.union(zcyl(0, 0, 5.96, ZH0 - 3.0, .3)).union(zcyl(0, 0, 7.0, -.12, .3))
    b = b.cut(bx(4.6, 9, -9, 9, ZH0 - 4, ZH0)).cut(bx(-9, -4.6, -9, 9, ZH0 - 4, ZH0))                                # two flats key the shaft to base_a
    b = b.cut(zcyl(0, 0, 11.2, 2.2, 6)).cut(zcyl(0, 0, 2.15, -80, 6)).cut(zcyl(0, 0, 3.7, -4.2, 6))                    # palm pad seat, M4 x 70
    for a in A_: b = screws_top(b, a)
    return one(b)
rail = lambda y0, y1, l0, l1, x0: bx(x0, 29.0, y0, y1, -57.6, -54.1).union(bx(x0, 29.0, l0, l1, -55.5, -54.1))
def rails(a, ri, x0): return f(rail(2.55, 4.1, 1.2, 2.6, 6.0).union(rail(-18.6, -17.1, -17.2, -15.7, x0)), a).intersect(ringz(RF - 1.2, ri, -58, -50)).intersect(zcyl(0, 0, 18.9, -60, -50).union(seg(RF, 5, a, -60, -50, .6)))
def floor_b():
    b = ringz(19.2, 6.4, ZFB, ZF)
    for a in B_: b = b.union(seg(45, 12, a, ZFB, ZF, .6))
    b = b.intersect(outline())
    b = b.cut(ringz(19.0, 11.5, -60.3, -50))                                                                       # cable groove
    for a in A_: b = b.cut(seg(20, 11.5, a, -60.3, -50, -5.75))                                                      # open toward the moving pair
    for a in B_:
        b = b.union(rails(a, 9.0, 17.0)).cut(f(bx(-9.0, 17.0, -40.0, -7.0, -60.3, -57.1).cut(zcyl(-DX, 0, 11.5, -61, -57)), a)).cut(ringz(19.2, 11.5, -60.3, -57.1).intersect(wedge(a + S0A, a + S1A, -61, -57)))
        for x, y in FSCR:                                                                 # M3 x 14 down into the shell, under the cartridge foot
            b = b.cut(az(zcyl(x, y, 1.7, -70, -50).union(zcyl(x, y, 3.05, ZF - 3.3, -50)), a))
    r, t = HOLE; b = b.cut(az(bx(r - 3.2, r + 3.2, -4.4, 4.4, -70, -50), t)).cut(az(bx(r - 3.2, 42, -4.4, 4.4, -59.0, -50), 37.0))
    for x, y in R45: b = b.cut(zcyl(x, y, 1.65, -70, -50)).cut(cone(x, y, 3.0, 1.65, ZFB - .01, ZFB + 1.5))
    return one(b)
def base_a():
    b = zcyl(0, 0, 19.8, ZH1, ZH0)
    for a in A_:
        b = b.union(seg(45, 5, a, ZH1, ZH0).union(seg(45, 19.7, a, ZH0 - .5, ZF, .6)).intersect(outline()))
        b = b.union(rails(a, 20.0, 18.0)).cut(f(bx(-9.0, 18.0, -40.0, -6.0, -60.8, -57.1), a))                               # wide pocket: the cable flexes here
    b = b.union(zcyl(0, 0, 16.8, ZB0, ZH1 + .5)).union(zcyl(0, 0, 14.98, ZB1 + .1, ZH1))
    b = b.cut(zcyl(0, 0, 10.95, -90, -67.3)).cut(bx(-12.6, 12.6, -1.6, 1.6, -90, -71.5))                             # keeper plug and its two keys
    b = b.cut(zcyl(0, 0, 6.05, ZH0 - 3.05, -50).cut(bx(4.68, 9, -9, 9, -70, -50)).cut(bx(-9, -4.68, -9, 9, -70, -50))).cut(zcyl(0, 0, 2.15, -90, -50))
    return one(b)
def keeper():                                                                 # clamps the inner ring of the 6806; holds the M4 nut; carries the drive slots
    b = zcyl(0, 0, 16.6, ZB1 - 1.8, ZB1).union(zcyl(0, 0, 10.8, ZB1 - 1.8, -67.5)).union(bx(-12.45, 12.45, -1.5, 1.5, ZB1 - .5, -71.7))
    b = b.cut(zcyl(0, 0, 10.75, -90, ZHORN + 2.8)).cut(hexz(0, 0, 7.1, -90, -68.8 - 1.6)).cut(zcyl(0, 0, 2.15, -90, -50))
    for r in (0, 90): b = b.cut(az(bx(-8.75, 8.75, -2.0, 2.0, -90, -72.0), r))
    return one(b)
def horn5():                                                                  # screwed to the horn of motor 5, plugs up into the keeper
    b = zcyl(0, 0, 10.4, ZHORN, ZHORN + 2.6)
    for r in (0, 90): b = b.union(az(bx(-8.6, 8.6, -1.9, 1.9, ZHORN + 2.5, -72.4), r))
    b = b.faces(">Z").edges().chamfer(.5)
    for sx in (-1, 1):
        for sy in (-1, 1): b = b.cut(zcyl(sx * 4.95, sy * 4.95, 1.65, -90, -60)).cut(cone(sx * 4.95, sy * 4.95, 1.65, 3.0, ZHORN + 1.1, ZHORN + 2.61))
    return one(b.cut(zcyl(0, 0, 3.6, -90, -60)).cut(zcyl(0, 0, 4.6, -74.2, -60)))
def oct_(x, y, c, d=0.): x, y, c = x - d, y - d, c - d * .586; return [(x, -y + c), (x, y - c), (x - c, y), (-x + c, y), (-x, y - c), (-x, -y + c), (-x + c, -y), (x - c, -y)]
OT, OB = (38.5, 38.5, 22.55), (38.4, 29.5, 13.0)                               # tail outline: regular octagon at the wrist, slimmer at the arm
def prism(o, z0, z1, d=0.): return cq.Workplane("XY", origin=(0, 0, z0)).polyline(oct_(*o, d)).close().extrude(z1 - z0)
def loft(o0, z0, o1, z1, d=0.):
    w = lambda o, z: cq.Wire.makePolygon([cq.Vector(x, y, z) for x, y in oct_(*o, d)], close=True); return cq.Workplane(obj=cq.Solid.makeLoft([w(o0, z0), w(o1, z1)], True))
def outline():                                                                # floor segments: octagon like the wrist, beveled on top, inside the swing of the motor housings
    o = lambda x: (x, x, x * .5858); return prism(o(37.4), -80, -60.4).union(loft(o(37.4), -60.4, o(35.0), ZF).intersect(zcyl(0, 0, 38.6, -61, -59.3).union(zcyl(0, 0, RF, -59.4, ZF)))).union(zcyl(0, 0, 30, ZF - 1, -50)).union(zcyl(0, 0, RF - 1.2, ZF - .5, -50).cut(zcyl(0, 0, 29, -60, -49)))
m5 = lambda w: az(w, PHI)                                                      # motor-5 frame -> hand
def shell():
    b = prism(OT, ZB1, ZSH).faces(">Z").edges().chamfer(1.4)
    for a in B_: b = b.union(seg(45, 20.6, a, ZSH - .5, ZFB).intersect(outline()))
    b = b.cut(zcyl(0, 0, 18.7, -90, -50)).cut(zcyl(0, 0, 21.03, -90, ZB0))
    for a in B_:
        for x, y in FSCR: b = b.cut(az(zcyl(x, y, 1.7, -90, -50).union(hexz(x, y, 5.6, -90, -71.0)), a))
    r, t = HOLE; b = b.cut(az(bx(r - 3.2, r + 3.2, -4.4, 4.4, -90, -50), t))
    for x, y in COLS: b = b.cut(m5(zcyl(x, y, 1.7, -90, -50).union(hexz(x, y, 5.6, -71.0, -50))))
    return one(b)
def plate5():                                                                 # motor 5 hangs from this; it also closes the bearing seat. The silver band at the wrist.
    b = prism((39.3, 39.3, 23.0), ZPL, ZB1).faces("<Z or >Z").edges().chamfer(.7)
    b = b.cut(zcyl(0, 0, 17.6, ZHORN + .6, -50)).cut(zcyl(0, 0, 10.9, -90, -50))
    s = bx(8.1 - 1.0, 35.6, -7.4, 7.4, ZPL - 1, ZPL + 1.4)                       # raised cover on the motor
    for x in (8.3, 29.0):
        for y in (-10.2, 10.2): s = s.union(zcyl(x, y, 1.15, -90, -50)).union(zcyl(x, y, 2.15, ZHORN - 1.3, -50))
    for x, y in COLS: s = s.union(zcyl(x, y, 1.7, -90, -50))
    r, t = HOLE; return one(b.cut(m5(s)).cut(az(bx(r - 3.2, r + 3.2, -4.4, 4.4, -90, -50), t)))
def sidecut(sy, z, w, h0, h1):                                                 # sloped louver through a +-y wall of the tail
    p = [(sy * 20, z + 5.5), (sy * 44, z - 2.2), (sy * 44, z - 5.2), (sy * 20, z + 2.5)]; return cq.Workplane("YZ", origin=(-w, 0, 0)).polyline(p).close().extrude(2 * w)
def tail():
    Z1 = ZPL; b = loft(OT, Z1, OT, Z1 - 7.0).union(loft(OT, Z1 - 7.0, OB, ZT + 7.0)).union(loft(OB, ZT + 7.0, (37.2, 28.3, 12.2), ZT))
    yw = lambda z: OT[1] + (OB[1] - OT[1]) * max(0, min(1, (Z1 - 7.0 - z) / (Z1 - 14.0 - ZT)))
    LZ = [-93.5 - 6.0 * k for k in range(5)]
    for sy in (-1, 1):                                                         # hoods over the slots, same language as the motor housings
        for z in LZ: y = yw(z); b = b.union(cq.Workplane("YZ", origin=(-13.5, 0, 0)).polyline([(sy * (y - 2), z + 2.9), (sy * (y + 1.2), z + .3), (sy * (y + 1.2), z - .6), (sy * (y - 2), z - .6)]).close().extrude(27.0))
    for k in range(5): y = -7.0 + 3.5 * k; b = b.union(cq.Workplane("XY", origin=(0, 0, -122.5)).polyline([(-38.2, y - 1.35), (-39.4, y - .45), (-39.4, y + .45), (-38.2, y + 1.35)]).close().extrude(11.5))      # grip ridges
    inner = loft(OT, Z1 + .1, OT, Z1 - 7.0, 2.6).union(loft(OT, Z1 - 7.0, OB, ZT + 7.0, 2.6)).intersect(bx(-60, 60, -60, 60, ZT + 4.6, 0)).union(prism(OB, ZT + 4.6, ZT + 7.1, 2.6))
    col = None
    for x, y in COLS:
        c = zcyl(x, y, 4.6, ZT, Z1); col = c if col is None else col.union(c)
    b = b.union(zcyl(0, 0, 15.7, ZT - 4.5, ZT + .5)); b = b.cut(inner.cut(col.intersect(loft(OT, Z1 + .1, OT, Z1 - 7.0).union(loft(OT, Z1 - 7.0, OB, ZT + 7.0)))))
    b = b.cut(bx(-10.8, 35.8, -13.0, 13.0, -118.5, -70))                         # motor
    for x, y in COLS: b = b.cut(zcyl(x, y, 1.7, -140, -70)).cut(zcyl(x, y, 3.1, -140, Z1 - 6.8))                  # M3 x 20 from below
    for sy in (-1, 1):
        for z in LZ: b = b.cut(sidecut(sy, z, 11.5, 0, 0).intersect(bx(-20, 20, sy * 30 - 15, sy * 30 + 15, -122, -84)))
    for i in range(4):
        t = math.radians(45 + 90 * i); x, y = 25 * math.cos(t), 25 * math.sin(t); b = b.union(hexz(x, y, 14.0, ZT + 1, ZT + 7.0).intersect(prism(OB, ZT, -100, 1.0))).cut(zcyl(x, y, 3.3, -140, -110)).cut(hexz(x, y, 10.2, ZT + 3.0, ZT + 20))
    b = b.cut(bx(-10.8, 35.8, -13.0, 13.0, -118.5, -70)).cut(zcyl(0, 0, 3, -140, -120))
    for x, y in COLS: b = b.cut(zcyl(x, y, 3.1, -140, Z1 - 6.8))
    b = b.cut(bx(14, 24, 20, 45, ZT + 7.6, ZT + 12.6)).cut(bx(10.6, 12.6, 20, 45, ZT + 7, ZT + 13)).cut(bx(25.4, 27.4, 20, 45, ZT + 7, ZT + 13))      # controller cable out, with cable-tie slots
    e = lambda w: w.rotate((0, 0, 0), (0, 0, 1), -90)                            # badge seat in the -x face, above the ridges
    s = cq.Workplane("YZ", origin=(-38.6, 0, -99.0)).transformed(rotate=(0, 0, 30)).polygon(6, 18.6 / math.cos(math.pi / 6)).extrude(1.7).union(cq.Workplane("YZ", origin=(-39, 0, -99.0)).circle(1.15).extrude(5))
    return one(m5(b.cut(s)))
def badge5(): return badge(5)
P4T = dict(palm_b=palm_b, palm_a=palm_a, floor_b=floor_b, base_a=base_a, keeper=keeper, horn5=horn5, shell=shell, plate5=plate5, tail=tail, badge5=badge5)
if __name__ == "__main__":
    _b.OUT = P4; _b.PARTS.update(P4T); write(sys.argv[1:] or list(P4T))
