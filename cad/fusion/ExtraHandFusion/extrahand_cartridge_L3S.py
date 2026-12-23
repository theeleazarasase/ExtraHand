"""L3S three-motor cartridge for the 12 V FEETECH ST-3215-C018."""
import math
from functools import partial

from extrahand_cartridge_L3 import L3, geo, lf, rect, rod_end_z

# FEETECH C018 mechanical drawing:
# https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/images/drawing.webp
SERVO_LENGTH = 45.23
SERVO_WIDTH = 24.73
SERVO_TOTAL_DEPTH = 36.5
SERVO_CASE_DEPTH = 29.0
SPLINE_DEPTH = 3.4
SPLINE_TEETH = 25
SPLINE_DIAMETER = 5.9
SHAFT_FROM_SHORT_END = 10.11  # VERIFY: near-end datum inferred from the drawing
FRONT_HOLES = (8.4, 29.1)  # VERIFY: axial offsets scaled from drawing
REAR_HOLES = (8.4, 32.6)  # VERIFY: axial offsets scaled from drawing
HOLE_HALF_WIDTH = 10.4  # VERIFY: scaled from drawing
MOUNT_SCREW_CLEARANCE = 3.2
REAR_SHAFT_DIAMETER = 6.0
REAR_SHAFT_DEPTH = SERVO_TOTAL_DEPTH - SERVO_CASE_DEPTH - SPLINE_DEPTH
COVER_PROJECTION = 2.7  # VERIFY: raised front cover on the long end of the case
STALL_TORQUE = 2.94
NO_LOAD_SPEED = 270
STALL_CURRENT = 2.7

LEVELS = (-44.0, -93.0, -142.0)
FACE_X = -6.5
REAR_X = FACE_X - SERVO_CASE_DEPTH
SHORT_END = SHAFT_FROM_SHORT_END
LONG_END = SERVO_LENGTH - SHORT_END
CRANK_R = L3["R"]
CRANK_HOME = L3["PHI0"]
CRANK_PIN = 5.5
CRANK_PIN_END_X = 1.5
CLAMP_SCREW_Y = 2.8
CLAMP_SCREW_Z = -19.3
CLAMP_HEAD_D = 5.5
CLAMP_HEAD_SEAT_X = 2.4
CLAMP_HEAD_HEIGHT = 3.0
COL_X = (-0.52, 3.55)
COL_Y = (-4.2, 1.5)
YOKE_X = (-0.6, 3.55)
YOKE_Y = (-4.2, 10.2)
YOKE_H = 10.0
GUIDE_Z = 10.0
GUIDE_FASTENER = (-3.4, 11.8)
KEEPER_T = 3.2
KEEPER_BAR = rect(3.82, 4.85, -5.4, 3.7)
KEEPER_ARM = [(3.82, 2.4), (4.83, 2.4), (4.15, 4.7), (-1.2, 15.1), (-5.95, 15.1),
              (-5.95, 9.1), (0.0, 5.2)]
KEEPER_POCKET = [rect(3.76, 4.95, -5.65, 3.95),
                 [(3.70, 2.1), (4.99, 2.1), (4.40, 4.8), (-1.05, 15.3), (-6.14, 15.3),
                  (-6.14, 8.90), (-0.08, 5.0)]]
GUIDE_PAD = rect(-6.3, -0.9, 9.25, 15.3)


def guide_heights(k):
    upper = LEVELS[:k + 1]
    return [level + GUIDE_Z for level in upper] + [
        (a + b) / 2 + GUIDE_Z for a, b in zip(upper, upper[1:])
    ]



def phi_of(displacement):
    """Return the crank angle for a vertical displacement from straight."""
    # The asymmetric travel uses roughly -33 to +48 degrees about the horizontal.
    return math.asin(math.sin(math.radians(CRANK_HOME)) + displacement / CRANK_R)


def build_cage_L3S(G, c):
    """Share the interface, with a rear servo bracket and column guide at each tier."""
    P = G.P
    body = geo._frame(G, c)
    geo._lock_keys(G, c, body)
    br = P("BASE_R")
    for k, (ang, z) in enumerate(zip(G.angles, LEVELS)):
        def plate(name, x0, x1, y0, y1, z0, z1, op="new"):
            return G.prism(c, f"L3S {name} {k}", geo.to_hand(rect(x0, x1, y0, y1), ang, br),
                           z0, z1, op, body if op == "cut" else None)

        # The 4 rear screws pass through two flanges. Open between flanges for
        # the rear shaft, bus plugs and access to the servo for removal.
        parts = []
        for y in (-HOLE_HALF_WIDTH, HOLE_HALF_WIDTH):
            parts.append(plate("servo flange", REAR_X - 2.4, REAR_X, y - 2.6, y + 2.6,
                               z - LONG_END, z - 4.5))
        # Two cross braces carry the side load off the long mounting flanges.
        for tier in (z - LONG_END, z - 10):
            parts.extend([
                plate("rear bridge", REAR_X - 8.0, REAR_X - 1.0, -13, 16, tier, tier + 3),
                plate("side tie", REAR_X - 2.4, -7, 12.8, 16, tier, tier + 3),
                plate("post connection", -12, -7.3, 13.5, 27, tier, tier + 3),
            ])
        # Each column is guided at its tier and at all tiers it passes above.
        guides = guide_heights(k)
        for guide in guides:
            parts.extend([
                plate("column collar", -1.5, 4.8, -5.6, 3, guide, guide + 3.3),
                plate("collar backing", -5.9, -1.25, -5.6, 2.4, guide - 0.4, guide + 3.3),
                plate("collar spine", -5.9, -3.3, -5.6, 14.0, guide - 3.0, guide + 0.2),
                G.prism(c, f"L3S guide arm {k}", geo.to_hand(
                    [(1.0, 2.7), (4.0, 2.7), (2.0, 15.4), (-1.3, 15.4)], ang, br),
                    guide, guide + 3.3),
                plate("guide brace", -12, 0.5, 13.2, 16, guide, guide + 3.3),
                G.prism(c, f"L3S keeper screw pad {k}", geo.to_hand(GUIDE_PAD, ang, br),
                        guide - 9, guide + 0.1),
                plate("keeper pad tie", -11.7, -5.8, 13.4, 16, guide - 9, guide + 3.3),
                plate("guide to post", -12, -7.3, 13.2, 27, guide, guide + 3.3),
            ])
        G.join(c, body, parts, f"L3S tier {k}")
        for guide in guides:
            plate("radial column entry", COL_X[0] - 0.24, 5.0,
                  COL_Y[0] - 0.24, COL_Y[1] + 0.24, guide - 0.5, guide + 3.8, "cut")
            for outline in KEEPER_POCKET:
                G.prism(c, f"L3S keeper recess {k}", geo.to_hand(outline, ang, br),
                        guide - 0.07, guide + 3.8, "cut", body)
            xy = geo.to_hand([GUIDE_FASTENER], ang, br)[0]
            G.cyl(c, f"L3S keeper screw passage {k}", "z", xy, P("PIN_CLR"),
                  guide - 10, 14, "cut", body)
            G.prism(c, f"L3S keeper nut pocket {k}",
                    geo.to_hand(geo.hexagon(*GUIDE_FASTENER, P("NUT_AF"), 0), ang, br),
                    guide - 9.1, guide - 6.7, "cut", body)

        # Square screw-clearance slots are extruded in Z because the brackets
        # are at arbitrary angles to the backend's cardinal sketch planes.
        half_hole = MOUNT_SCREW_CLEARANCE / 2
        for offset in REAR_HOLES:
            for y in (-HOLE_HALF_WIDTH, HOLE_HALF_WIDTH):
                plate("rear mounting slot", REAR_X - 3.1, REAR_X + 0.5,
                      y - half_hole, y + half_hole,
                      z - offset - half_hole, z - offset + half_hole, "cut")
    geo._frame_finish(G, c, body)


def build_servo(G, c, z):
    width = SERVO_WIDTH / 2
    b = G.prism(c, "STS3215 case", rect(REAR_X, FACE_X, -width, width),
                z - LONG_END, z + SHORT_END)
    G.prism(c, "raised front cover", rect(FACE_X - 0.1, FACE_X + COVER_PROJECTION, -width, width),
            z - LONG_END, z - 6.0, "join", b)
    G.cyl(c, "rear idler", "x", (0, z), REAR_SHAFT_DIAMETER, REAR_X - REAR_SHAFT_DEPTH,
          REAR_SHAFT_DEPTH + 0.1, "join", b)
    # Root envelope. The detailed rotating spline fits the crank and is
    # verified on an actual servo before installing the other two drives.
    G.cyl(c, "output spline root envelope", "x", (0, z), 5.35, FACE_X - 0.1,
          SPLINE_DEPTH + 0.1, "join", b)
    front_cover = FACE_X + COVER_PROJECTION
    for front, x, offsets in [(True, front_cover, FRONT_HOLES), (False, REAR_X, REAR_HOLES)]:
        for offset in offsets:
            for y in (-HOLE_HALF_WIDTH, HOLE_HALF_WIDTH):
                d = 2.0 if front else 2.5
                start = x - 2 if front else x - 0.1
                G.cyl(c, "servo mounting pilot", "x", (y, z - offset), d, start, 2.1, "cut", b)
    G.tag(c, "module", "servo_STS3215", b)


def build_crank(G, c, z):
    phi = phi_of(0)
    pin_xy = (CRANK_R * math.cos(phi), z + CRANK_R * math.sin(phi))
    b = G.cyl(c, "crank disc", "x", (0, z), 18.0, -3.05, 2.2)
    G.cyl(c, "spline hub", "x", (0, z), 9.0, FACE_X + 0.15, 3.55, "join", b)
    G.cyl(c, "crank pin", "x", pin_xy, CRANK_PIN, -0.95, CRANK_PIN_END_X + 0.95, "join", b)
    # This printable spline clearance is provisional until checked on the
    # delivered horn. Each tooth relief overlaps the root bore.
    G.cyl(c, "spline root clearance", "x", (0, z), 5.48, FACE_X, 3.46, "cut", b)
    groove_r = SPLINE_DIAMETER / 2 - 0.13
    for tooth in range(SPLINE_TEETH):
        angle = math.tau * tooth / SPLINE_TEETH
        at = (groove_r * math.cos(angle), z + groove_r * math.sin(angle))
        G.cyl(c, f"spline relief {tooth + 1}", "x", at, 0.49, FACE_X, 3.46, "cut", b)
    G.cyl(c, "horn M3 retention hole", "x", (0, z), 3.3, -3.4, 3, "cut", b)
    # Flush head keeps the retention screw clear of the moving yoke.
    G.cyl(c, "horn screw counterbore", "x", (0, z), 5.6, -2.3, 1.65, "cut", b)
    G.tag(c, "gear", "crank_L3S", b)


def build_pusher(G, c, z):
    yoke_z = z + CRANK_R * math.sin(phi_of(0))
    bottom = rod_end_z(G) - 0.7
    top = -15.9
    bx0, bx1 = -10.5, CLAMP_HEAD_SEAT_X
    by0, by1 = -4.3, 6.1
    b = G.prism(c, "rod clamp", rect(bx0, bx1, by0, by1), bottom, top)
    G.prism(c, "pusher column", rect(*COL_X, *COL_Y), yoke_z + YOKE_H / 2 - 0.5, bottom + 0.55, "join", b)
    G.prism(c, "pusher yoke", rect(*YOKE_X, *YOKE_Y),
            yoke_z - YOKE_H / 2, yoke_z + YOKE_H / 2, "join", b)
    G.prism(c, "pin travel slot", rect(YOKE_X[0] - 0.1, 1.8, 0.65, 8.6),
            yoke_z - 2.95, yoke_z + 2.95, "cut", b)
    G.prism(c, "rod clamp slit", rect(-0.25, 0.25, by0 - 0.1, by1 + 0.1),
            bottom + 0.25, top + 0.1, "cut", b)
    G.cyl(c, "rod socket", "z", (0, 0), 2.1, bottom + 0.7, top - bottom, "cut", b)
    G.cyl(c, "clamp screw passage", "x", (CLAMP_SCREW_Y, CLAMP_SCREW_Z),
          G.P("PIN_CLR"), bx0 - 1, bx1 - bx0 + 2, "cut", b)
    G.prism(c, "M3 clamp nut pocket", geo.hexagon(CLAMP_SCREW_Y, CLAMP_SCREW_Z, G.P("NUT_AF"), 0),
            bx0 - 0.1, bx0 + 2.3, "cut", b, axis="x")
    G.tag(c, "structure", "pusher_L3S", b)


def build_keepers(G, c, k):
    for i, z in enumerate(guide_heights(k)):
        b = G.prism(c, "keeper rail", KEEPER_BAR, z, z + KEEPER_T)
        G.prism(c, "keeper mounting arm", KEEPER_ARM, z, z + KEEPER_T, "join", b)
        G.cyl(c, "keeper M3 clearance", "z", GUIDE_FASTENER, G.P("PIN_CLR"),
              z - 0.1, KEEPER_T + 0.2, "cut", b)
        G.tag(c, "structure", f"column_keeper_L3S_{i}", b)


def build_drive_L3S(G, c, k):
    z = LEVELS[k]
    build_servo(G, c, z)
    build_crank(G, c, z)
    build_pusher(G, c, z)
    build_keepers(G, c, k)


def components():
    return [("cage_L3S", "hand", build_cage_L3S, "L3S")] + [
        (f"drive_L3S_{k}", f"station:{k}", partial(build_drive_L3S, k=k), "L3S")
        for k in range(len(LEVELS))
    ]
