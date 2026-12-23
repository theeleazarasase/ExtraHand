"""Sim to real: with the fitted servos, find the lowest grip torque that holds every test object, then add margin.
  python sim/tune.py --fingers 3 --servo sim/servo_v2.json
Each try: grip, let the object hang, shake it sideways at 0.5 g. Held means it moved less than 5 mm."""
import argparse; from servo_model import *; from multiprocessing import Pool
TQ = (.06, .10, .15, .20, .25, .30, .36, .4375); CASES = [(o, mu, ms) for o in OBJ for mu, ms in ((.6, 1.), (.5, 1.), (.5, 1.5))]; MASS = dict(ball=.075, cube=.080, can=.120)
def holds(n, P, tq, obj, mu, mass):
    h = Hand(n, P, obj, mu, mass); h.reset(-20.); h.on = True; h.limit[:] = tq / STALL; g = math.radians(68 if n == 3 else 54); t0 = math.radians(-20)
    for k in range(int(2.6 / DT)): h.goal[:] = min(t0 + math.radians(45) * k * DT, g); h.step()
    h.pinned = False; m = h.m.body_mass[h.o]
    for k in range(int(1.6 / DT)):
        t = k * DT; h.d.xfrc_applied[h.o, 0] = .5 * 9.81 * m * math.sin(2 * math.pi * 3 * (t - .4)) if t > .4 else 0; h.step()
    return h.slip() * 1000 < 5
def one(a): n, P, tq, (o, mu, ms) = a; return tq, o, mu, ms, holds(n, P, tq, o, mu, MASS[o] * ms)
if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("--fingers", type=int, choices=(3, 4), default=3); a.add_argument("--servo"); a.add_argument("--margin", type=float, default=1.5); A = a.parse_args(); P = load_servo(A.servo, A.fingers) if A.servo else None
    with Pool(6) as p: R = p.map(one, [(A.fingers, P, tq, c) for tq in TQ for c in CASES], chunksize=2)
    ok = {tq: sum(r[4] for r in R if r[0] == tq) for tq in TQ}
    for tq in TQ: print(f"{tq:.3f} N m: held {ok[tq]} of {len(CASES)}" + ("" if ok[tq] == len(CASES) else "   dropped " + ", ".join(sorted({r[1] for r in R if r[0] == tq and not r[4]}))))
    good = [tq for i, tq in enumerate(TQ) if all(ok[x] == len(CASES) for x in TQ[i:])]
    if not good: print("no torque in range holds everything: keep the limit and change the pads or the object")
    else: b = min(good[0] * A.margin, TQ[-1]); print(f"use torque_nm = {b:.3f} in the grip step ({b/good[0]:.1f} times the lowest that always held)")
