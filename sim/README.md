# extraHand simulation (MuJoCo)

The hand was called TriGait while this simulation was written; it is now extraHand everywhere.
Moved here from `hand_ablation/` of the Underactuated_Hand_MuJoCo project. The plan is `../docs/CORL_PLATFORM_PLAN.md`; the proofs are in `../docs/PROOFS.md`.

The new hand from `../docs/CORL_PLATFORM_PLAN.md`: three identical fingers at 120° on a Ø80 mm palm (the CAD grew it to Ø86; the simulated palm disc does not affect contact),
each with a ±40° base swivel and two flexion joints (45 / 35 mm links) curled by one tendon with
elastic return. The tendon model is the one from the Yale Model O twin (`twin.py` in the original `hand_ablation/` study). Five actuation cartridges change
**only** the tendon/actuator coupling; every configuration has the same bodies, joints and qpos layout.

![extraHand in each configuration](extrahand.png)

| File | What it does |
|---|---|
| `extrahand.py` | Parametric generator. `build(cfg)` returns MJCF for the ladder `A6/A4/A3/A2/A1` and the extended candidates `A9/A6d/A4c/H3/C1`; running it writes `models/extrahand_*.xml`. Geometry, spring/tendon and mechanism constants are named at the top. `Drive` maps actions to controls and holds the rules MJCF cannot express (A4c clutches, C1 camshaft). |
| `extrahand_rank.py` | The §4.1 rank test (docs/PROOFS.md, Proof 2) → `results_extrahand_rank.md/.json` |
| `extrahand_env.py` | `ExtraHandRotateEnv(cfg)`: gymnasium env, palm-down continuous rotation about the palm normal |
| `extrahand_smoke.py` | env checker + fixed policies + 20k-step PPO for A6 and A3 → `results_extrahand_smoke.json` |
| `extrahand_gaits.py` | scripted-gait screen for all 10 designs (30 s, go = ≥ 0.3 rad/s, no drop) → `results_extrahand_gaits.md/.json`, `extrahand_gaits.png` |
| `extrahand_render.py` | → `extrahand.png` (ladder), `extrahand_candidates.png` (candidates mid-gait) |

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt     # from the repo root
cd sim && ../.venv/bin/python extrahand.py && ../.venv/bin/python extrahand_rank.py && ../.venv/bin/python -W ignore extrahand_smoke.py && ../.venv/bin/python -W ignore extrahand_gaits.py && ../.venv/bin/python -W ignore extrahand_render.py
```

**How the cartridges are modelled.** An independent spool is one fixed tendon over a finger's prox +
dist joints (moment-arm ratio 0.65) with a motor on it. The whiffletree is one tendon over all three
fingers with coefficients ÷3: it averages the excursions and splits the force, and its spool is assumed
3× smaller, so each finger sees the same maximum torque as in A6. The ring gear is one position servo
on finger 0's swivel, with equality constraints tying the other two swivels to it, all turning the same
way. A locked swivel is an equality holding the joint at 0.

**Rest pose.** The proximal joint springs rest 17° open (`PROX_REST = -0.3`). The gait screen found
that a straight rest pose leaves 1 mm to the sphere. The two holders push the object into the
relocating finger, which then drags it backwards; the straight pose halved A6's rotation rate.

**Extended candidates.** These keep the same fingers and palm; only the mechanism changes.

| Design | Motors | Mechanism | Key parameters |
|---|---|---|---|
| A9 | 9 | A position servo on every joint (sim-only ceiling) | kp 1 N·m/rad |
| A6d | 6 | Two tendons per finger, routed either side of the swivel axis. Their sum curls the finger; their difference swivels it against a centring spring (Amazing Hand-style differential). | swivel moment arm 1.0 × proximal, spring 0.3 N·m/rad |
| A4c | 4 | 3 spools plus a geared ring turning continuously. A swivel clutches to the ring while its tendon command is > 0.5, trips 0.08 rad before the −40° stop, and re-latches only after its 0.15 N·m/rad return spring has brought it back. | ring ≤ 2 rad/s |
| H3 | 3 | Each tendon also crosses its swivel. A spring preloaded against the +40° stop holds the swivel until the curled finger is blocked by contact; extra tension then swivels it. | moment arm 1.0, spring 0.15 N·m/rad, trigger at tendon ≈ 0.7 |
| C1 | 1 | H3 fingers with their three tendons driven 120° apart by one camshaft; the lobe shape is the best H3 profile | cam ≤ 1 rev/s |

The rank test is generalised for two of these. For A4c, S depends on the gait phase: the ring drives
only the engaged holders, and the relocating finger's unloaded swivel follows its return spring. For
H3 and C1, the tendon column is contact-constrained: K dq = Rᵀ δT − Aᵀλ with A dq = 0, so a blocked
finger's tension goes into its swivel.

**Rank test.** The hand grasps the 54 mm sphere palm-down in each configuration. The test uses 8 grasps:
flexion 0.5 or 0.8, the object centred or offset by 2 mm, and swivel 0 or 0.25 rad. Each grasp has 3
holding pairs (i, j); finger k is the one relocating.
- **(P) power stroke**, as in PROOFS.md: does G_ij·u = [ρ_i, ρ_j, 0, 0] have a solution? Here
  G_ij = [t_iᵀJ_i; t_jᵀJ_j; n_iᵀJ_i; n_jᵀJ_j]·S, with J taken at the force-weighted contact point, n_i the
  contact normal, t_i = n̂ × r_i normalised, and ρ_i = |n̂ × r_i|. S has one column per motor. A spool's
  column is the elastic-return direction K⁻¹Rᵀ; the compliant flexion mode is not a column.
- **(R) relocation**, added to make PROOFS.md's "third finger releases" explicit. While both holding
  contacts stay still (u ∈ null G_ij), finger k needs two independent actuated directions,
  rank [t_kᵀJ_k; n_kᵀJ_k]·S·N = 2, so that it can lift off and also move sideways to re-grasp at a new
  angle.
- **Continuous rotation** requires both (P) and (R) for every pair at every grasp.

| Config | Motors | (P) power stroke residual, best / worst | (R) relocation: σ₂ margin, min | Bounded z-rotation | **Continuous rotation possible** |
|---|---|---|---|---|---|
| A6 | 6 | 0.000 / 0.000 (pass) | 0.198 (pass) | yes | **yes** |
| A4 | 4 | 0.000 / 0.268 (symmetric grasps only) | 0 (fail) | yes | **no** |
| A3 | 3 | 0.997 / 1.000 (fail) | 0 (fail) | no | **no** |
| A2 | 2 | 0.000 / 0.270 (symmetric grasps only) | 0 (fail) | yes | **no** |
| A1 | 1 | 0.999 / 1.000 (fail) | 0 (fail) | no | **no** |
| A9 | 9 | 0.000 / 0.000 (pass) | 0.190 (pass) | yes | **yes** |
| A6d | 6 | 0.000 / 0.000 (pass) | 0.039 (pass) | yes | **yes** |
| A4c (phase-dependent S) | 4 | 0.000 / 0.352 (symmetric grasps only) | 0.146 (pass) | yes | **symmetric grasps only** |
| H3 (contact-constrained S) | 3 | 0.000 / 0.000 (pass) | 0 (fail) | yes | **no** (needs sliding) |
| C1 (contact-constrained S) | 1 | 0.079 / 0.339 (fail) | 0 (fail) | no | **no** (needs sliding) |

(R) is a rank test: the failing designs give exactly 0, and σ₂ is reported as a conditioning margin.
A6d spans the same motions as A6 but with a 5× smaller margin.

What this says:
- **A3 and A1:** with the swivel locked, a fingertip moves only in its flexion plane. No motor command
  turns the object about the palm normal.
- **A4 and A2:** the ring gear *can* turn the object, but only when the grasp is symmetric. A 2 mm
  offset already leaves a 27% residual. The decisive failure is relocation: the ring moves the holding
  pair whenever it moves the third finger, so the third finger can never reset. The rotation is
  therefore bounded by the ±40° swivel range.
- This **confirms the A4 row of PROOFS.md, for a different reason than the plan gives.** The plan says
  "zero net torque". A ring gear turns all three swivels the same way, so the net torque is not zero;
  what blocks continuous rotation is the coupled relocation.
- **A6** passes both conditions at every grasp tested.
- **Not modelled:** contacts are assumed to stick. Rolling and sliding gaits are outside the test.

**Scripted-gait screen** (`extrahand_gaits.py`). Every design runs a 3-phase finger gait for 30 s.
The screen keeps the best of 48–128 gait settings, including the mirror-image gait (swivel sweep and
wave order both flipped) wherever the mechanism allows it. The hand is mirror-symmetric, so the sign of
the rate is only the direction; designs are ranked by |rate|. Go means |rate| ≥ 0.3 rad/s with no drop.
"Swing contact" is the share of swing time a finger still presses on the object (> 0.05 N).

![gait screen](extrahand_gaits.png)

| Design | Motors | Best rate (rad/s) | Rotation in 30 s (rad) | Swing contact | Gait settings that dropped | Go |
|---|---|---|---|---|---|---|
| A9 | 9 | −1.396 | −41.9 | 53% | 0/128 | **GO** |
| A6 | 6 | −0.605 | −18.2 | 100% | 37/128 | **GO** |
| A6d | 6 | +0.357 | +10.7 | 98% | 74/128 | **GO** |
| A3 | 3 | +0.356 | +10.7 | 61% | 25/96 | **GO** (beats the rank test; see below) |
| A4c | 4 | +0.273 | +8.20 | 99% | 49/64 | no-go (continuous; just under the threshold) |
| H3 | 3 | +0.087 | +2.62 | 100% | 0/90 | no-go (continuous, slow) |
| C1 | 1 | +0.080 | +2.39 | 100% | 0/6 | no-go (continuous, slow) |
| A4 | 4 | +0.044 | +1.32 | 89% | 32/128 | no-go (slip creep) |
| A2 / A1 | 2 / 1 | ≤ 0.007 | ≤ 0.21 | — | — | no-go |

**Reading:**
- **A9 was gait-limited, not actuation-limited.** Before 2026-10-20 its proximal servos could only
  command 0 to 1.6 rad, so its fingers could never open to the 17° spring rest that A6's slack tendon
  reaches. The swing finger could not lift off, and it dragged the object back (the same failure the
  open rest pose fixed for A6). With the actuator range matching the joint range, and a slack command
  mapped to the spring rest (`direct_targets`), A9 reaches 1.40 rad/s, 2.3× A6. It is the only design
  whose swing finger actually leaves the object for about half the swing.
- **A6 does not lift its swing finger.** The finger stays on the object through 100% of the swing, at
  about the same normal force as the holders. Its rotation is a sliding ratchet: two fingers sweeping
  one way slowly beat one finger sweeping back fast. This is outside the rank test's sticking-contact
  assumption, and hardware friction will decide whether it transfers.
- **A3 rotates continuously with the swivels locked**, using a flexion-only travelling wave in the
  mirrored order. Quaternion yaw confirms it: +9.1 rad in 30 s. The object drifts 13 mm off-centre on
  average, but A6 and A9 drift 8–12 mm too. This contradicts the rank test's "no" for A3, so either
  the test's sticking assumption is too strong (the gait rolls or slides the object) or the contact
  model is too forgiving. Check it with contact-parameter sweeps (`impratio`, `solref`, friction)
  before it goes in a paper.
- **Other fixed cartridges** match the rank test: A4 only creeps by slip, and A2 and A1 stay flat.
- **Mechanism designs.** A4c (4 motors) reaches 0.27 rad/s, and H3 and C1 (3 motors and 1 motor)
  reach 0.08–0.09 rad/s. They get there by breaking the test's assumptions: phase-dependent coupling
  for A4c, and sliding relocation for H3 and C1.

![candidates mid-gait](extrahand_candidates.png)

**Environment** (`extrahand_env.py`).
- **Action:** one value in [-1, 1] per motor. These are absolute targets: tendon command (a+1)/2, swivel a·40°.
- **Observation:** hand qpos and qvel, the previous action, and the object's position, quaternion and
  angular velocity (privileged), plus 6 touch sensors (distal and proximal link of each finger).
- **Control rate:** 20 Hz, with 25 physics substeps of 2 ms each.
- **Reward:** clip(ω·n_palm, ±1 rad/s), minus 10 on a drop. A drop means the object moved more than 3 cm
  from its grasped position, and it ends the episode.
- **Reset:** every episode starts from a settled palm-down grasp.
- **Speed:** about 2,300 env steps/s on one Mac CPU core.

**Smoke test** (3 episodes × 200 steps = 10 s; return = Σ clipped ω):

| | hold grasp | random actions | swivel stroke ±20° @ 0.5 Hz | PPO, 20k steps (≈11 s) |
|---|---|---|---|---|
| A6 | 0.0, no drop | −7.8; drops after 75 steps | +1.2, \|ω\| 0.27 rad/s (back and forth) | mean return −8.8, episode length 30 (drops while exploring) |
| A3 | 0.0, no drop | −14.1; drops after 53 steps | 0 (no swivel to sweep) | mean return −10.1, length 42 |

The reward has the right sign and scale, and holding gives exactly 0. With the open rest pose,
random tendon commands drop the sphere, so the drop penalty is exercised. The 20k-step PPO run only
shows that the training loop works; a real policy needs on the order of 10⁸ steps (MJX on a GPU, per
the plan).

**Still to do:**
- Train PPO on A6, A4, A3 and A4c to test whether any policy beats the rank-test bound.
- Use the cylinder and rounded-cube objects (`build(obj="cylinder")` exists; the cube does not).
- Add domain randomisation.
- Swap in the Fusion-generated geometry once the CAD exists.
- System-ID the spring rates, as was done for the Model O.

