## L3S (hardware build) vs A3 (tendon), same task

| Design | Fingers | Hold: prox / dist angle | Servo or tendon output | Sag in 5 s | Shake ±3 mm at 3 Hz (1.1 g) | Best scripted gait: twist rate | Tilt 95th | Steady gaits | **Go** |
|---|---|---|---|---|---|---|---|---|---|
| A3 | tendon | 2° / 41° | 0.70, 0.70, 0.70 | 4.3 mm | held (worst 1.3 mm) | +0.142 rad/s | 17° | 51/96 | **no-go** |
| L3S | linkage, STS3215 | 2° / 2° | 0.35, 0.35, 0.35 | 0.2 mm | held (worst 0.2 mm) | +0.000 rad/s | 1° | 64/96 | **no-go** |

Go: |twist rate| ≥ 0.3 rad/s for 30 s, no drop, tilt95 ≤ 20°. Servo output: L3S proximal torque (N·m, limit 0.35); A3 tendon command scaled to N·m at the proximal joint.
