| Config | Motors | Flexion | Swivel | (P) power stroke residual, best / worst | (R) relocation: σ₂ margin, min | Bounded z-rotation | **Continuous rotation possible** |
|---|---|---|---|---|---|---|---|
| A6 | 6 | 3 spools | independent | 0.000 / 0.000 (pass) | 0.198 (pass) | yes | **yes** |
| A4 | 4 | 3 spools | ring | 0.000 / 0.268 (symmetric grasps only) | 0.000 (fail) | yes | **no** |
| A3 | 3 | 3 spools | locked | 0.997 / 1.000 (fail) | 0.000 (fail) | no | **no** |
| A2 | 2 | 1 spool + whiffletree | ring | 0.000 / 0.270 (symmetric grasps only) | 0.000 (fail) | yes | **no** |
| A1 | 1 | 1 spool + whiffletree | locked | 0.999 / 1.000 (fail) | 0.000 (fail) | no | **no** |
| A9 | 9 | 9 position servos | independent | 0.000 / 0.000 (pass) | 0.190 (pass) | yes | **yes** |
| A6d | 6 | 2 tendons / finger, sum | difference of the 2 tendons | 0.000 / 0.000 (pass) | 0.039 (pass) | yes | **yes** |
| A4c (phase-dependent S) | 4 | 3 spools | continuous ring + tension clutches | 0.000 / 0.352 (symmetric grasps only) | 0.146 (pass) | yes | **symmetric grasps only** |
| H3 (contact-constrained S) | 3 | 3 spools | contact-triggered (tendon, preloaded spring) | 0.000 / 0.000 (pass) | 0.000 (fail) | yes | **no** |
| C1 (contact-constrained S) | 1 | 1 camshaft -> 3 tendons | contact-triggered | 0.079 / 0.339 (fail) | 0.000 (fail) | no | **no** |
| L3S | 3 | 3 servos, four-bar linkage fingers | locked | 1.000 / 1.000 (fail) | 0.000 (fail) | no | **no** |

(P) passes at residual < 0.05; (R) is a rank test (σ₂ > 0.001; failing designs give exactly 0) and σ₂ is the conditioning margin. Each config tested at up to 8 palm-down grasps of a 54 mm, 75 g sphere (flexion 0.5/0.8, centred/offset object, swivel 0/0.25 rad where a servo or ring sets it) x 3 holding pairs. Sticking contacts assumed: a gait that relocates a finger by sliding is outside the test.
