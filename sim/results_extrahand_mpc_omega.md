## Sampling MPC, cost = omega

16 plans per step, 0.6 s horizon, replanned every 0.1 s, 30 s per run, seeds (0, 1, 2). A dropped run counts as 0 rad/s. Go: twist rate ≥ 0.3 rad/s, no drop, 95th-percentile tilt ≤ 20°.

| Design | Motors | Seed | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th / max (deg) | Dropped | Go |
|---|---|---|---|---|---|---|---|
| A3 | 3 | 0 | 0.275 | 0.259 | 33 / 58 / 65 | no | no-go |
| A3 | 3 | 1 | 0.181 | 0.199 | 63 / 95 / 109 | no | no-go |
| A3 | 3 | 2 | 0.236 | 0.222 | 41 / 67 / 107 | no | no-go |
| **A3** | | **mean ± sd** | **0.231 ± 0.039** | **0.227 ± 0.025** | | 0/3 | 0/3 |
| L3S | 3 | 0 | 0.011 | 0.011 | 15 / 19 / 19 | no | no-go |
| L3S | 3 | 1 | 0.030 | 0.029 | 26 / 32 / 33 | no | no-go |
| L3S | 3 | 2 | 0.007 | 0.006 | 37 / 37 / 38 | no | no-go |
| **L3S** | | **mean ± sd** | **0.016 ± 0.010** | **0.015 ± 0.010** | | 0/3 | 0/3 |
