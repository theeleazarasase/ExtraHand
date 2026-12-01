## Sampling MPC, cost = twist

16 plans per step, 0.6 s horizon, replanned every 0.1 s, 30 s per run, seeds (0, 1, 2). A dropped run counts as 0 rad/s. Go: twist rate ≥ 0.3 rad/s, no drop, 95th-percentile tilt ≤ 20°.

| Design | Motors | Seed | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th / max (deg) | Dropped | Go |
|---|---|---|---|---|---|---|---|
| A3 | 3 | 0 | 0.158 | 0.145 | 13 / 18 / 20 | no | no-go |
| A3 | 3 | 1 | 0.107 | 0.096 | 17 / 20 / 20 | no | no-go |
| A3 | 3 | 2 | 0.092 | 0.183 | 18 / 37 / 158 | yes at 18.2 s | no-go |
| **A3** | | **mean ± sd** | **0.088 ± 0.066** | **0.080 ± 0.060** | | 1/3 | 0/3 |
| L3S | 3 | 0 | 0.005 | 0.005 | 18 / 19 / 19 | no | no-go |
| L3S | 3 | 1 | 0.020 | 0.019 | 14 / 20 / 20 | no | no-go |
| L3S | 3 | 2 | 0.038 | 0.031 | 9 / 21 / 51 | yes at 21.6 s | no-go |
| **L3S** | | **mean ± sd** | **0.008 ± 0.009** | **0.008 ± 0.008** | | 1/3 | 0/3 |
