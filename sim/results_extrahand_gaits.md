| Design | Motors | Twist rate (rad/s) | ω·n rate (rad/s) | Tilt median / 95th (deg) | Centre drift (mm) | Swing contact | Steady gaits | Holds on 5 starts | **Go** | Fastest gait at any tilt | Best gait parameters |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A6 | 6 | -0.589 | -0.605 | 10 / 15 | 12 | 100% | 74/128 | 4/5 | **GO** | -0.634 @ 119° | T=0.8, A=0.65, s=0.6, Tsw=0.2, Tst=1.0, mirror=-1 |
| A9 | 9 | -0.463 | -0.448 | 9 / 17 | 8 | 58% | 18/128 | 2/5 | **GO** | -1.446 @ 152° | T=1.5, A=0.65, s=0.67, Tsw=0.2, Tst=0.8, mirror=1 |
| A6d | 6 | +0.365 | +0.357 | 11 / 19 | 8 | 98% | 32/128 | 1/5 | **GO** | +0.365 @ 19° | T=0.8, A=0.65, s=0.6, Tsw=0.35, Tst=1.0, mirror=1 |
| A4c | 4 | +0.240 | +0.240 | 3 / 6 | 12 | 100% | 12/64 | 0/5 | **no-go** | +0.274 @ 25° | T=1.5, A=0.5, s=0.6, Tsw=0.35, Tst=1.0 |
| A4 | 4 | -0.016 | -0.016 | 13 / 15 | 11 | 98% | 13/128 | 0/5 | **no-go** | -0.211 @ 168° | T=1.0, A=0.5, s=0.6, Tsw=0.35, Tst=0.8, mirror=1 |
| A2 | 2 | -0.007 | -0.007 | 2 / 2 | 14 | 100% | 128/128 | 0/5 | **no-go** | -0.007 @ 2° | T=1.0, A=0.65, s=0.6, Tsw=0.2, Tst=1.0, mirror=1 |
| A3 | 3 | +0.142 | +0.133 | 11 / 17 | 9 | 95% | 51/96 | 0/5 | **no-go** | +0.305 @ 31° | T=0.6, s=0.67, Tsw=0.2, Tst=1.0, mirror=-1 |
| A1 | 1 | -0.000 | -0.000 | 1 / 2 | 11 | 99% | 34/96 | 0/5 | **no-go** | +0.091 @ 168° | T=1.5, s=0.6, Tsw=0.35, Tst=1.0, mirror=1 |
| H3 | 3 | +0.092 | +0.087 | 3 / 4 | 1 | 100% | 90/90 | 0/5 | **no-go** | +0.092 @ 4° | T=0.6, s=0.6, t0=0.5, Tsw=0.35 |
| C1 | 1 | +0.077 | +0.072 | 3 / 5 | 2 | 100% | 6/6 | 0/5 | **no-go** | +0.077 @ 5° | T=1.5 |

Go: |twist rate| ≥ 0.3 rad/s over 30 s, no drop, 95th-percentile tilt ≤ 20°. Twist is the rotation about the palm normal from the swing-twist split of the orientation change; ω·n is the old metric (integral of ω·n_palm), which also counts tumbling. Steady gaits: gaits in the grid with no drop and tilt95 ≤ 20°. Holds on 5 starts: the best gait re-run from 4 more random start offsets, counting runs that still meet Go.
