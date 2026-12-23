"""Loads, play and strength of the v2 drive, next to the old L3S drive and a tendon drive on the same servo. Quasi-static."""
import math, json, numpy as np
from params import *
TP, TD = .35, .2275                                  # same joint loads as the L3S check, N m
A = np.arange(OPEN_DEG, CLOSE_DEG + .1, 1.0); d = 1e-4; rows = []
for a in A:
    p = pose(a); th = p["th"]; dq = (q2(th + d) - q2(th - d)) / (2 * d); T = TP + TD * dq
    u = (p["K"] - p["C"]) / LINK_L; k = p["K"] - p["P1"]; arm = abs(k[0] * u[1] - k[1] * u[0])
    D_ = p["D"] - p["P2"]; w = (p["D"] - p["B0"]) / COUP_L; ac = abs(D_[0] * w[1] - D_[1] * w[0])
    rows.append((a, math.degrees(p["q"]), T, T * 1000 / arm, arm, TD * 1000 / ac, ac, dq))
R = np.array(rows); F, Fc, Ts = R[:, 3].max(), R[:, 5].max(), R[:, 2].max()
bend = lambda F, L, D: 32 * F * L / (math.pi * D ** 3)
# play, worst case, one side of the slot to the other. bearings: 0.013 mm radial play class MC3; pin in PETG press fit: 0; drilled coupler holes +0.05
play_link = 2 * .013; prox_play = .5 + max(math.degrees(play_link / r[4]) for r in rows)
dist_play = max(math.degrees(2 * .06 / r[6]) for r in rows)
# servo limit so that nothing passes its allowable
E = dict(peak_servo_torque=Ts, servo_rated=.98, servo_stall=2.94, link_force=F, coupler_force=Fc,
         horn_screw_bending=bend(F, 2.4 + 1.5, 2.7), link_tension=F / ((1.03 + 2.2) * 3), coupler_tension=Fc / (2 * 1.6 * 2.6), coupler_pin_bending=bend(Fc, .25 + 1.3, 3),
         pin_K_bearing_petg=.8 * F / (3 * 2.35), tongue_pin_petg=6 * Fc * (.25 + 1.3 + 3.6) / (3 * 7.2 ** 2) + Fc / (3 * 7.2), tongue_bending=6 * (TP + TD) * 1000 / (5 * 9 ** 2),
         proximal_play_deg=prox_play, distal_play_deg=dist_play, tip_play_mm=math.radians(prox_play) * (LP + LD) + math.radians(dist_play) * LD,
         tip_force_at_rated=.98 / ((LP + LD) / 1000) , tip_force_end_20pct=588 / (LP + 35 * (1 + rows[20][7])), tip_force_sensor_20pct=588 / (LP + 20 * (1 + rows[20][7])), coupling_error=float(np.abs(R[:, 0] - R[:, 1]).max()))
mu = lambda m, wrap: math.exp(m * wrap)
for a in (0, 30, 68): E[f"tendon_loss_{a}deg_mu0.10_0.20"] = [round(1 - 1 / mu(m, math.radians(2 * a) + math.radians(20)), 3) for m in (.1, .2)]
if __name__ == "__main__":
    for k, v in E.items(): print(f"{k:32} {v if isinstance(v, list) else round(float(v), 3)}")
    json.dump({k: v if isinstance(v, list) else float(v) for k, v in E.items()}, open("loads.json", "w"), indent=1)
