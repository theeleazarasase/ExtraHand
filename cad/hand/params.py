"""extraHand v2: one source of truth for geometry and kinematics.  Units mm, degrees where named *_deg.

Finger frame: x radial (outward), y tangential (finger width), z up from the palm face. The finger curls toward -x.
Each finger is one drawer-style module: STS3215 servo + carrier + finger. The servo horn is the crank.
Servo geometry measured from the SO-ARM100 STEP model (STS3215_03a.step, Apache-2.0)."""
import math
import numpy as np

# two hands share one cartridge: V2 has three slots, V3 has four. Same finger frame, moved outward by dx in the hand
HANDS = {3: dict(angles=(90.0, 210.0, 330.0), dx=0.0, m6=15.0, exit=-104.0, close=68.0), 4: dict(angles=(45.0, 135.0, 225.0, 315.0), dx=4.0, m6=25.7, exit=-100.0, close=54.0)}      # close: past this an empty finger reaches the drive link across the palm
BASE_R = 35.0                       # proximal joint radius
P1Z = 12.0                          # proximal joint height above the palm face
LP, LD = 45.0, 35.0
OPEN_DEG, CLOSE_DEG = -20.0, 68.0

# servo
XS, ZS = 17.0, -18.8                # output shaft axis in the finger frame
S0 = 18.55                          # y = servo_axial - S0; leaves one M3 nut (2.4 mm) between horn and link as a shoulder
SV = dict(top=10.2, bottom=35.2, half=12.4, front=15.9, rear=-15.9, conn=-19.4, horn=18.7, horn_r=10.0)
R_HORN = 4.95 * math.sqrt(2)        # M3 holes of the horn: 7.00 mm from the shaft, measured in the servo STEP; check with calipers
HORN_FACE = SV["horn"] - S0

# layers across the finger (y)
CHEEK_N, COUP, TONGUE, LINK, CHEEK_P = (-9.1, -5.8), (-5.55, -2.95), (-2.7, 2.3), (2.55, 5.55), (5.8, 9.1)
W = 18.2
PIN, PIN_SNUG, PIN_RUN = 3.0, 2.95, 3.05      # steel dowel; press-fit hole in PETG; drilled running hole in the coupler
BRG_S, BRG_L = (6.0, 2.5), (8.0, 3.0)         # MR63ZZ in the proximal cheeks, MR83ZZ in the drive link

# drive: exact parallelogram, so servo angle = finger angle
OP = (BASE_R - XS, P1Z - ZS)
LINK_L = math.hypot(*OP)
K_DEG = math.degrees(math.atan2(OP[1], OP[0])) + 90 - 0.5 * (OPEN_DEG + CLOSE_DEG)   # lever direction with the finger straight
# coupler: crossed four-bar
B0 = (6.5, 50.0); D = (6.5, 155.0)

YE = -49.4                          # end face of the motor housing: 9 mm behind the servo sockets for plugs and wire bends
P1 = np.array([BASE_R, P1Z]); O = np.array([XS, ZS])
def pol(r, d): return np.array([r * math.cos(math.radians(d)), r * math.sin(math.radians(d))])
def rot(v, t): c, s = math.cos(t), math.sin(t); return np.array([v[0] * c - v[1] * s, v[0] * s + v[1] * c])
B0W = P1 + pol(*B0)
COUP_L = float(np.hypot(*(P1 + [0, LP] + pol(*D) - B0W)))

def q2(th):
    """Distal angle (rad) for a proximal angle th (rad): the root nearest th."""
    from math import hypot
    P2 = P1 + rot((0, LP), th); f = lambda q: hypot(*(P2 + rot(pol(*D), th + q) - B0W)) - COUP_L
    g = [th - .30 + .01 * i for i in range(61)]; v = [f(x) for x in g]; r = []
    for i in range(60):
        if v[i] * v[i + 1] <= 0:
            a, b = g[i], g[i + 1]
            for _ in range(50):
                m = (a + b) / 2
                if f(a) * f(m) <= 0: b = m
                else: a = m
            r.append((a + b) / 2)
    return min(r, key=lambda x: abs(x - th)) if r else None

def pose(deg):
    th = math.radians(deg); q = q2(th); P2 = P1 + rot((0, LP), th)
    k = rot(pol(R_HORN, K_DEG), th)
    return dict(th=th, q=q, P1=P1, P2=P2, K=P1 + k, C=O + k, B0=B0W, D=P2 + rot(pol(*D), th + q))
