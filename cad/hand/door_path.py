"""Can a door come off by hand? Searches slide + swing moves in the horizontal plane (door stays level), other doors and all fingers in place. Run: door_path.py [door.stl]"""
import sys, math, heapq, time
from check import *
from manifold3d import CrossSection
Zs = (-50.0, -30.0, -20.0, -8.0, -3.0, -1.0); TOL = .03                  # mm2 overlap allowed per level
d = trimesh.load(sys.argv[1]) if len(sys.argv) > 1 else mesh("door"); d.merge_vertices(); D = man(d)
B = [man(mesh("frame"))]
for k in (1, 2): m = mesh("door"); m.apply_transform(Rz(120 * k)); B.append(man(m))
for k, a in enumerate(ANGLES):
    for m in finger(-20 if k == 0 else 0).values(): m.apply_transform(Rz(a)); B.append(man(m))
lev = []
for z in Zs:
    f = CrossSection()
    for b in B: f = f + b.slice(z)
    lev.append((D.slice(z).simplify(.01), f.simplify(.01)))
c = math.radians(90 + 26 - 8.4); piv = np.array([46.6 * math.cos(c), 46.6 * math.sin(c)]); t = np.array([math.sin(c), -math.cos(c)]); n = np.array([math.cos(c), math.sin(c)])   # t: away from the hook, n: outward
def hit(s):
    u, v, th = s[0] * .25, s[1] * .25, s[2] * .5; q = piv + u * t + v * n
    return any((a.translate((-piv[0], -piv[1])).rotate(th).translate((float(q[0]), float(q[1]))) ^ f).area() > TOL for a, f in lev if not a.is_empty())
t0 = time.time(); start = (0, 0, 0); print("seated overlap free:", not hit(start)); Q = [(0, 0, start)]; prev = {start: None}; seen = 0; goal = None
score = lambda s: -(1.0 * s[1] + .5 * abs(s[2]) + .3 * s[0])
while Q and time.time() - t0 < 50:
    _, _, s = heapq.heappop(Q); seen += 1
    if s[1] * .25 > 14: goal = s; break
    for m in ((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1),(1,0,1),(1,0,-1),(0,1,1),(0,1,-1),(1,1,0)):
        q = tuple(a + b for a, b in zip(s, m))
        if q in prev or abs(q[2]) > 60 or q[0] < -20 or q[0] > 60 or q[1] < -12: continue
        if hit(q): continue
        prev[q] = s; heapq.heappush(Q, (score(q), len(prev), q))
if goal:
    path = []; s = goal
    while s: path.append(s); s = prev[s]
    path = path[::-1]; print("door comes off:", [(round(a * .25, 2), round(b * .25, 2), round(c_ * .5, 1)) for a, b, c_ in path[::max(1, len(path) // 14)]], "(slide mm, out mm, swing deg)")
else:
    r = list(prev); print("NO PATH; states", len(r), "furthest slide/out/swing", max(a[0] for a in r) * .25, max(a[1] for a in r) * .25, min(a[2] for a in r) * .5, max(a[2] for a in r) * .5, "queue", len(Q))
