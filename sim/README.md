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
| `extrahand_sensitivity.py` | re-runs each design's best gait under one modelling change at a time (torsional friction, pad friction, fruit mass, latency) → `results_extrahand_sensitivity.md/.json` |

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

**Scripted-gait screen** (`extrahand_gaits.py`). Every design runs a 3-phase finger gait for 30 s. The
screen searches 48–128 gait settings per design, including the mirror-image gait (swivel sweep and wave
order both flipped) where the mechanism allows it; the hand is mirror-symmetric, so the sign of a rate
is only its direction.

Rotation is scored as **twist**: the rotation about the palm normal from the swing-twist split of the
object's orientation change. The first version integrated ω·n_palm, which also counts a tumbling
object (see "Gaps" below). **Go** needs |twist rate| ≥ 0.3 rad/s over 30 s, no drop, and the object's
axis within 20° of the palm normal (95th percentile). The best steady gait is then re-run from 4 more
random start offsets.

![gait screen](extrahand_gaits.png)

| Design | Motors | Twist rate (rad/s) | Tilt median / 95th | Swing contact | Holds on 5 starts | Go | Fastest gait at any tilt |
|---|---|---|---|---|---|---|---|
| A6 | 6 | −0.589 | 10° / 15° | 100% | 4/5 | **GO** | −0.63 @ 119° |
| A9 | 9 | −0.463 | 9° / 17° | 58% | 2/5 | **GO** | −1.45 @ 152° |
| A6d | 6 | +0.365 | 11° / 19° | 98% | 1/5 | **GO** (fragile) | +0.37 @ 19° |
| A4c | 4 | +0.240 | 3° / 6° | 100% | 0/5 | no-go | +0.27 @ 25° |
| A3 | 3 | +0.142 | 11° / 17° | 95% | 0/5 | no-go | +0.31 @ 31° |
| H3 | 3 | +0.092 | 3° / 4° | 100% | 0/5 | no-go | +0.09 @ 4° |
| C1 | 1 | +0.077 | 3° / 5° | 100% | 0/5 | no-go | +0.08 @ 5° |
| A4 | 4 | −0.016 | 13° / 15° | 98% | 0/5 | no-go | −0.21 @ 168° |
| A2 / A1 | 2 / 1 | ≤ 0.007 | ≤ 2° | — | 0/5 | no-go | ≤ 0.09 |

Full table: `results_extrahand_gaits.md`. "Swing contact" is the share of swing time a finger still
presses on the object (> 0.05 N); "fastest gait at any tilt" is what the old metric would have picked.

**Reading:**
- **A6 is the only robust go.** It keeps the axis within 15° and meets Go from 4 of 5 starts. Its swing
  finger never leaves the object: the rotation is a sliding ratchet, two fingers sweeping one way
  slowly beating one finger sweeping back fast. Pinning the object's centre on the palm axis stops it
  (0.61 → 0.02 rad/s), so it also relies on the object shifting sideways.
- **A9's earlier 1.40 rad/s was tumbling.** That gait tipped the object's axis by a median 41° (up to
  74°). With the axis held, A9 manages 0.46 rad/s from 2 of 5 starts. Its fingers really do lift off
  (58% swing contact), but its gait does not set the rotation direction reliably (see sensitivity).
- **A3 (swivels locked) is back to no-go**, in line with the rank test. Its earlier 0.36 rad/s needed
  the fingers to release fully and the object to rock (axis tilt up to 35°).
- **A6d passes once, from 1 of 5 starts,** and fails with realistic torsional friction (below).
- **Mechanism designs** (A4c, H3, C1) rotate steadily and keep the axis level (tilt95 ≤ 6°), but below
  the 0.3 rad/s bar.
- **Fixed couplings A4, A2, A1** stay flat, as the rank test predicts.

![candidates mid-gait](extrahand_candidates.png)

**Environment** (`extrahand_env.py`).
- **Action:** one value in [-1, 1] per motor. These are absolute targets: tendon command (a+1)/2, swivel a·40°.
- **Observation:** hand qpos and qvel, the previous action, and the object's position, quaternion and
  angular velocity (privileged), plus 6 touch sensors (distal and proximal link of each finger).
- **Control rate:** 20 Hz, with 25 physics substeps of 2 ms each.
- **Reward:** clip(ω·n_palm, ±1 rad/s), minus 10 on a drop. A drop means the object moved more than 3 cm
  from its grasped position, and it ends the episode.
- **Reset:** every episode starts from a settled palm-down grasp.
- **Info:** `twist` (rotation about the palm normal, rad), `tilt` (deg), `drift` (centre offset, m) and
  the old `rotation` (∫ω·n). `max_tilt_deg` optionally ends an episode when the axis tips too far.
- **Speed:** about 2,300 env steps/s on one Mac CPU core.

**Smoke test** (3 episodes × 200 steps = 10 s; return = Σ clipped ω). Run before the touch-sensor fix,
so the PPO column used the old 37-value observation; rerun it with stable-baselines3 installed.

| | hold grasp | random actions | swivel stroke ±20° @ 0.5 Hz | PPO, 20k steps (≈11 s) |
|---|---|---|---|---|
| A6 | 0.0, no drop | −7.8; drops after 75 steps | +1.2, \|ω\| 0.27 rad/s (back and forth) | mean return −8.8, episode length 30 (drops while exploring) |
| A3 | 0.0, no drop | −14.1; drops after 53 steps | 0 (no swivel to sweep) | mean return −10.1, length 42 |

The reward has the right sign and scale, and holding gives exactly 0. With the open rest pose,
random tendon commands drop the sphere, so the drop penalty is exercised. The 20k-step PPO run only
shows that the training loop works; a real policy needs on the order of 10⁸ steps (MJX on a GPU, per
the plan).

**Sensitivity** (`extrahand_sensitivity.py`). Each design's best steady gait, one modelling change at a
time, 3 starts each: mean twist rate in rad/s, and how many starts meet Go.

| Design | baseline | torsion 5 mm | torsion 2 mm | μ 0.8 | μ 0.6 | mass 110 g | latency 50 ms |
|---|---|---|---|---|---|---|---|
| A6 | −0.40 (2/3) | −0.67 (3/3) | −0.66 (3/3) | −0.55 (3/3) | −0.19 (0/3) | −0.38 (2/3) | −0.41 (2/3) |
| A6d | +0.36 (1/3) | −0.01 (0/3) | −0.04 (0/3) | +0.83 (3/3) | +0.78 (0/3) | +0.18 (0/3) | +0.32 (0/3) |
| A9 | −0.46 (2/3) | +0.60 (3/3) | +0.76 (3/3) | −0.71 (0/3) | −0.81 (0/3) | −0.39 (1/3) | −0.45 (1/3) |
| A4c | +0.22 (0/3) | +0.23 (0/3) | +0.22 (0/3) | +0.10 (0/3) | +0.11 (0/3) | +0.25 (0/3) | +0.18 (0/3) |
| A3 | +0.14 (0/3) | +0.20 (0/3) | +0.21 (0/3) | +0.15 (0/3) | +0.08 (0/3) | +0.19 (0/3) | +0.14 (0/3) |
| A4 | −0.01 (0/3) | −0.02 (0/3) | −0.02 (0/3) | −0.01 (0/3) | −0.00 (0/3) | −0.01 (0/3) | −0.01 (0/3) |

- **A6 holds up.** With realistic torsional friction it is faster and meets Go from every start; it
  needs pad friction μ ≥ 0.8 (fails at 0.6).
- **A6d's go depends on the model's 20 mm torsional friction.** At 2–5 mm it stops rotating.
- **A9's direction flips** when only the torsional friction changes, and at μ 0.8 or 0.6 it rotates fast
  but tips past 20°. Its scripted gait does not control the object; a learned policy may.
- **The no-go designs stay no-go** under every change.

**Gaps found in the original simulation** (2026-10-21):
1. **The rotation metric counted tumbling.** ∫ω·n_palm rewards an object that rolls over; it made A9 look
   2.3× faster than A6 and gave A3 a go. Fixed: twist + tilt + drift, Go needs tilt95 ≤ 20°.
2. **Touch observations were not touch.** The env indexed `sensordata` by sensor id instead of address,
   so the three "touch" values were the object's height and two angular-velocity components (privileged
   state). Fixed.
3. **Touch sites missed the contacts.** The 2 mm fingertip sites never registered; about half of each
   finger's force goes through the proximal link and only ~20% through the fingertip sphere. Touch now
   uses pad-sized sites on the distal and proximal links (6 values; the observation grows from 37 to 40).
4. **Torsional friction is too high.** The model's 0.02 m spin-friction length is a 20 mm patch on a
   7.5 mm fingertip; a silicone pad patch is a few mm. A6d's result depends on it. Not changed yet:
   set it from a pad measurement (see Still to do).
5. **One start state per gait.** The screen ranked gaits from a single start; it now re-runs the best
   gait from 4 more offsets, and A6d (1/5) and A9 (2/5) turn out fragile.
6. **The grasp is enveloping, not fingertip.** Proximal links carry about half the contact force. The
   rank test merges each finger's contacts into one force-weighted point, which hides that; its verdicts
   still hold at the 6–10 mm offsets seen during gaits, but A6's relocation margin for one pair falls to
   0.008 at 10 mm (threshold 0.001).
7. **The rank test assumes sticking contacts,** but A6's swing finger slides instead of lifting. The
   test predicts the go/no-go split correctly; it does not describe how A6 rotates.
8. **Not modelled yet:** a stem (fruit attached to a branch), objects other than the sphere, tendon
   routing friction beyond joint damping, servo current limits on the tendon motors, and orientations
   other than palm down.

**Still to do:**
- Measure pad torsional and sliding friction on a real fruit and set `torsion`/`PAD_FRICTION` from it
  (gap 4); keep pads at μ ≥ 0.8.
- Train PPO on A6, A4, A3 and A4c to test whether any policy beats the rank-test bound.
- Use the cylinder and rounded-cube objects (`build(obj="cylinder")` exists; the cube does not).
- Add domain randomisation.
- Swap in the Fusion-generated geometry once the CAD exists.
- System-ID the spring rates, as was done for the Model O.


## L3S: the hardware build, simulated from the CAD (Dec 2026)

`L3S` in `extrahand.py` is the cartridge being built: three linkage fingers on three FEETECH STS3215 servos, with the swivels keyed at 0. It is
built from the real CAD. `export_l3s_cad.py` exports the parts from `cad/` (`preview.build()`, `linkfinger.py`, the L3S cartridge) into
`assets/l3s/`:
- **Real meshes:** the palm shell, mount, cage, servos, cranks, pushers, and each finger's base, links, coupler, slider, rod, drive link, and TPU pads.
- **Collision:** the finger base, links, pads, and palm collide (convex hulls of the CAD meshes). PETG friction is 0.5 and TPU pads 1.2.
- **Coupling:** the four-bar ties the distal joint to the proximal one. The drive train (coupler, slider and rod, drive link, crank, pusher) follows
  the proximal angle through polynomials fitted to the CAD kinematics. Checked against the CAD from −10° to 90°, every pin is within 0.013 mm.
- **Servo:** each STS3215 is a position servo on the proximal joint, limited to the 0.35 N·m the drive was sized for (`cad/l3s_margins.py`).

| Run | File | L3S result |
|---|---|---|
| Grasp, hold 5 s, shake ±3 mm at 3 Hz on each axis | `extrahand_l3s.py` → `results_l3s.md` | Pinches the 54 mm ball with nearly straight fingers (2°). Sags 1.3 mm and holds through the shake. |
| Scripted-gait screen (A3 gait family as proximal targets) | same | **+0.41 rad/s twist, tilt 17° median / 19° 95th, no drop: Go, and it holds on 5 of 5 starts.** 76 of 96 gaits are steady. Swing fingers lift off (0.3% swing contact). |
| Sampling MPC, twist and ω·n costs | `extrahand_mpc.py` → `results_extrahand_mpc_*.md` | 0.01–0.07 rad/s. MPC does not find the gait the scripted screen finds. |
| Videos | `extrahand_video.py L3S`, `extrahand_l3s.video('L3S')` | `media/extrahand_L3S_gait.mp4`, `media/extrahand_L3S_grasp_shake.mp4` |

On the same task the tendon A3 gets 0.14 rad/s (no-go). With the original ω·n cost, A3 MPC turns at 0.23 rad/s but the ball tilts 58–95°.

An earlier primitive-geometry L3S (capsule links, no pads) did not rotate the ball at all. The rotation comes from the real
contact geometry, the TPU pads and link profiles, so expect it to depend on pad friction and shape. Collision uses convex hulls of
the CAD meshes, so hardware is the real test. The ball's start height uses the same rule as the other designs.
