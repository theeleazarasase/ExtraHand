## Sampling MPC, cost = omega

16 plans per step, 0.6 s horizon, replanned every 0.1 s, 30 s per run, seeds (0, 1, 2). A dropped run counts as 0 rad/s. Go: twist rate ≥ 0.3 rad/s, no drop, 95th-percentile tilt ≤ 20°.

| Design | Motors | Seed | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th / max (deg) | Dropped | Go |
|---|---|---|---|---|---|---|---|
| A3 | 3 | 0 | 0.275 | 0.259 | 33 / 58 / 65 | no | no-go |
| A3 | 3 | 1 | 0.181 | 0.199 | 63 / 95 / 109 | no | no-go |
| A3 | 3 | 2 | 0.236 | 0.222 | 41 / 67 / 107 | no | no-go |
| **A3** | | **mean ± sd** | **0.231 ± 0.039** | **0.227 ± 0.025** | | 0/3 | 0/3 |
| L3S | 3 | 0 | 0.115 | 0.117 | 12 / 19 / 21 | no | no-go |
| L3S | 3 | 1 | 0.083 | 0.084 | 18 / 24 / 29 | no | no-go |
| L3S | 3 | 2 | 0.000 | 0.000 | 1 / 1 / 1 | no | no-go |
| **L3S** | | **mean ± sd** | **0.066 ± 0.048** | **0.067 ± 0.049** | | 0/3 | 0/3 |
