# extraHand CAD

> The hands being built now (V2, V3, V4T) are in [`hand/`](hand/README.md). This page covers the earlier cartridge study and its L3S drive.

The parametric Fusion 360 master model of extraHand. It covers the 12-station palm, three underactuated fingers, four
swappable actuation cartridges (A6, A4, A3, A1) on one shared interface, and the mount for the arm's ISO 9409-1-50 tool
flange. It follows the same pattern as the arm's
`ArmV1Fusion` script:
- Fusion is the source of truth.
- A Python file seeds the parameters.
- Every run rebuilds the design from the current parameter values and exports `params.json`, STL and STEP files for the
  simulation side.

![preview](preview.png)

## Files

| File | Role |
|---|---|
| `hand_params.py` | Parameter seed: names, expressions, units and comments. It matches the MuJoCo model (`sim/extrahand.py`). |
| `export_fusion_defaults.py` | Writes `fusion/ExtraHandFusion/extrahand_defaults.json` from the seed. |
| `fusion/ExtraHandFusion/extrahand_geometry.py` | The feature list, written once against a small backend interface. Both Fusion and the preview build from it. |
| `fusion/ExtraHandFusion/ExtraHandFusion.py` | The Fusion script: user parameters, components, joints, exports and the project save. |
| `preview.py` | Offline build with trimesh and manifold. Renders `preview.png` and `cartridges.png`, checks interference at several finger poses for every cartridge, checks the shared interface, and estimates mass. |
| `export_print.py` | Print-ready finger parts (`out/print/`). See [Printing the fingers](#printing-the-fingers). |
| `linkfinger.py` | Linkage finger variant: kinematics, collision sweep, render and print files. See [Linkage finger](#linkage-finger-variant-l). |
| `render_figures.py` | Figures for the brief (`figures/cad_overview.png`) and per-part volumes and masses. |
| `test_fusion_stub.py` | Runs the whole Fusion script against a stub API, to catch Python and expression errors without Fusion. |

## Run it in Fusion

1. `cd cad && ../.venv/bin/python export_fusion_defaults.py [A6|A4|A3|A1]` (after changing `hand_params.py`, or to pick
   which cartridge Fusion shows; the default is A6).
2. In Fusion, open **Utilities ▸ Add-Ins ▸ Scripts and Add-Ins**, click **+** and choose `cad/fusion/ExtraHandFusion`, then run
   **ExtraHandFusion**. Use an empty design, or the hand's own design.
3. To change the hand, edit **Modify ▸ Change Parameters** and run the script again. Your edited values are kept.
   - All four cartridges and the zero clips are built every run. Only the chosen cartridge is visible; to swap in Fusion,
     toggle the light bulbs of the `extrahand cage_*`, `drive_*`, `ring_A4` and `whiffle_A1` occurrences.
   - Outputs go to `cad/out/fusion/`: `params.json` (each part is tagged with its cartridge), one STL per body per
     finger, and `extrahand.step`.
   - The script offers to save the design to the Fusion project **extraHand**.
   - The run log is `fusion/ExtraHandFusion/last_run.log`.

## Check it without Fusion

```bash
python3 -m venv .venv && .venv/bin/pip install trimesh manifold3d mujoco matplotlib numpy scipy
cd cad && ../.venv/bin/python preview.py && ../.venv/bin/python test_fusion_stub.py
```

Last preview run (v0.2):

| Cartridge | Bodies (all watertight) | XL330 | Hand mass | Interference (home, rest on the stop, grasp, grasp at ±40° swivel) |
|---|---|---|---|---|
| A6 | 51 | 6 | 285 g | none |
| A4 | 48 | 4 | 260 g | none |
| A3 | 45 | 3 | 224 g | none (swivel poses skipped: the swivels are keyed) |
| A1 | 37 | 1 | 190 g | none (swivel poses skipped) |

- **Interface checks (all four pass):**
  - The palm's clamp lugs, swept up the full cartridge height, touch nothing in any cartridge, so the palm can be
    lowered on and lifted off.
  - At each sector gear's pitch point there is a cartridge part: an A6 pinion, the A4 ring, or an A3/A1 lock key.
  - The three couplers sit at the same points in every cartridge: on the swivel axes, at z = -22.
  - The zero clips fit on the palm with no interference.
  - The joint stops engage at -17° (proximal) and 0° (distal). Nothing else in a finger touches over the full flexion
    range.
- **Expected contact:** curling an empty hand to 60°/60° makes the three fingers touch at the centre. That is the only
  contact the check reports, in every cartridge.
- **Mass** is the whole hand, printed parts plus 18 g per servo. The target is 350 g.
- **Clearances:**
  - Tendon to the A6 swivel servo: 5.0 mm. Coupler to the A6 swivel servo: 2.5 mm.
  - Flexion servo corner to the palm wall: 3.9 mm. A4 ring servo corner to the palm wall: 6.5 mm.
  - Body height below the palm face, including the spigot: 111 mm (unchanged).

## Printing the fingers

```bash
cd cad && ../.venv/bin/python export_print.py      # -> out/print/*.stl, one copy of each part, in print orientation
```

| File | Qty | Size (mm) | Material | Orientation |
|---|---|---|---|---|
| `base.stl` | 3 | 18 × 14 × 28.5 | PETG or PLA+, 0.12–0.16 mm layers, 4 walls | Upright, shaft down, so the Ø5 shaft and the Ø1.5 tendon bore print round. Use tree supports under the collar. |
| `prox.stl` | 3 | 57 × 14 × 17 | PETG or PLA+, 0.16 mm layers, 4 walls, 40 % gyroid | Dorsal face down, so the clevis slot prints as clean vertical walls. The band anchors stand on the bed. Use tree supports, touching the bed only, under the dorsal face and the knuckles. |
| `dist.stl` | 3 | 43 × 14 × 18 | Same as `prox` | Same as `prox` |
| `prox_pad.stl`, `dist_pad.stl` | 3 each | domed, 3.0 / 3.5 mm at the crown | TPU 95A | Flat back down, dome up |

The finger parts do not depend on the cartridge or the motors, so they can be printed now.

After printing:
No drill is needed. Every joint is an M3 socket-head screw, and the holes are sized to use straight off the printer.

1. **Joints.** Each fork has a 3.3 mm clearance hole on its +y side and an M3 nut pocket on its -y side. Each tongue has a
   3.5 mm running hole, so the joint turns on the screw.
   - Press a nut into the pocket. Push the screw in from the +y side through the fork, the tongue and the far fork, and
     thread it into the nut.
   - Tighten until the joint just stops wobbling, then back off a quarter turn so it swings freely. The nut can't turn
     in its pocket, so the joint holds its setting; check it again after the first few hours of use.
   - If a printed hole comes out tight, run the screw through it once to clear it, or twist a 3 mm hex key through it.
2. **Tendon channels.** Clear them with a needle, or the end of a guitar string. The 0.5 mm line runs freely even if
   the channel prints a little small.
3. **Shaft.** Check the base shaft against an MR105 bearing (5 mm bore) and sand it to a sliding fit.
4. **Pads.** The pads are domed: 3.5 mm thick at the centre of the fingertip pad (3.0 mm on the proximal pad), 1.5 mm at the rim, so the contact patch grows as they press. Press each pad's four holes onto the four PETG pegs on the palm side of its link. No glue.

Hardware for 3 fingers:
- 6 × M3 × 16 socket-head screws and 6 × M3 nuts (M3 × 14 also works and sits flush)
- 0.5 mm braided PE line
- 6 nitrile O-rings for the elastic return (below)
- No glue: the tendon is held by a stopper knot (a doubled figure-8) at the tip hole, and the pads press onto pegs
- 3 × MR105ZZ bearings, for when they go into the palm

### Elastic return

Each joint is opened by one O-ring that spans the joint on the dorsal side:
- **Proximal joint:** the O-ring loops over a bar on the base and a bar low on `prox`.
- **Distal joint:** the O-ring loops over a bar high on `prox` and a bar on `dist`.

The bars sit about 9.5 mm behind the pin axis, which is the band's moment arm. Two printed stop tabs set the rest pose
and take the band preload:
- **Proximal:** a tab on the tongue lands on the base bridge at -17°, the simulation's spring rest (`PROX_MIN`).
- **Distal:** a tab lands on the end of the proximal beam at 0°.

The preview checks this: at each stop angle the tab just touches, and 4° further open it collides. Over the full
flexion range nothing else in the finger touches.

Separate bands, one per joint, keep the joints independent, like the torsion springs in the simulation. A single cord
across both joints, with moment arms in the same ratio as the tendon's, would leave the finger floppy along one
combination of the two joint angles.

Starting sizes for nitrile 70A O-rings (sized for the simulation's stiffness: 0.06 N·m/rad proximal, 0.20 distal):

| Joint | Cross-section | Inner diameter | Gives about |
|---|---|---|---|
| Proximal | 1.0 mm | 10 mm | 0.05 N·m/rad |
| Distal | 2.5 mm | 12.5 mm | 0.24 N·m/rad |

These are estimates: the band runs as two strands about 15 mm (proximal) and 20 mm (distal) long, nitrile E taken as
about 5.5 MPa, and the moment arm is 9.5 mm. Rubber stiffness varies, so weigh the result on the bench (spring scale on the
fingertip, or a system-ID run) and swap sizes to tune. The distal joint should stay about 3 times stiffer
than the proximal, so the proximal closes first. The inner diameters are chosen so the bands are lightly stretched at
rest and hold each joint on its stop.

Not in this set yet:
- **Swivel sector gear.** Its teeth are not modelled; the CAD shows a pitch-circle disc. An m0.5 gear needs a resin print
  or a bought gear. The fingers work without it for a flexion-only test.

## Linkage finger (variant L)

![linkage finger](figures/linkfinger.png)

A coupled four-bar finger, for comparison with the tendon finger. One motion curls it: the distal joint follows the
proximal within about 1.5° over -10° to 90°. It sits on the same palm station as the tendon finger: Ø5 swivel shaft,
collar and sector gear. Pulling the push rod down 7.1 mm closes the finger, pushing it opens it, and it holds wherever
the rod stops. There are no springs, and it does not wrap around objects the way the tendon finger does.

| Part | What it does |
|---|---|
| Push rod | Ø2 × 35.13 mm stainless steel, cut from Ø2 × 100 mm stock. It clamps into the slider and runs down the hollow swivel shaft (Ø2.4 bore). |
| Slider | Slides in a channel in the base. It prints together with the drive link as one print-in-place part: the slider pin is captive in the link with 0.3 mm clearance. |
| Drive link | Slider → crank pin on the proximal link, a slider-crank with 4.5 mm crank radius and a 12.5 mm link. |
| Coupler bar | Base pivot → distal pivot, both 5 mm from their joint pins. It ties the distal angle to the proximal angle. |
| Proximal link | Two 2.4 mm side plates joined by a dorsal and a palmar web; the links run between the plates. |

The geometry is in `fusion/ExtraHandFusion/extrahand_linkfinger.py`. Fusion builds it as the hidden `fingerL`
components. `linkfinger.py` solves the kinematics, checks every part against every other at 10° steps over the stroke
(no contact anywhere), renders `figures/linkfinger.png`, and writes the print files to `out/print/linkfinger/`.

```bash
cd cad && ../.venv/bin/python linkfinger.py
```

**Printing (one finger):** `extrahand_linkfinger.3mf` fits a 180 mm bed. Use PETG or PLA+, 0.12–0.16 mm layers and
tree supports on build plate only.
- **Base:** upright.
- **Proximal and distal links:** dorsal face down.
- **Coupler:** flat.
- **Driver** (slider and drive link, one print-in-place object): back face down. Keep it together in the slicer.

The pads are separate TPU STLs, printed with the back down. Per finger, use four M3 × 16 screws and nuts for the two
main joints, the slider clamp and the K pivot. Shorten the K screw to 7.0 mm under its head and deburr it. B0, D and
the captive slider hinge remain printed.

**Assembly:**
1. **Driver.** Work the print-in-place hinge back and forth a few times until it swings freely.
2. **Rod.** Cut and deburr the steel rod. Seat it in the slider's Ø2.1 socket and tighten the M3 × 16 side clamp.
   Feed the rod down through the base and hollow swivel shaft, then drop the slider into its channel.
3. **Coupler.** Hang it on the printed pin on the base tongue, on the -y side.
4. **Proximal link.** Fit the shortened K screw through its captive nut and into the drive link's top hole. The drive
   link must pivot freely. Slide the plates over the base tongue, set the proximal joint screw with its head on -y and
   its nut in the +y pocket, then back the screw off a quarter turn from snug.
5. **Distal link.** Put its tongue between the plates at the top, with the coupler's top hole on the distal pin. Fit
   the distal joint screw the same way.
6. **Pads.** Press the domed TPU pads onto the pegs on the palm side.
7. **Check.** Pull the rod down: the finger should curl smoothly to a hook. Push it up: the finger should straighten.
   If a printed pin binds, sand it lightly.

The plates keep the coupler and the drive link on their pins, so nothing needs clips.

**Differences from the tendon finger (and the simulation):**
- **Height:** the proximal pin is 23 mm above the palm instead of 12, to make room for the slider. The finger is 11 mm
  taller.
- **Tools:** the zero clips do not fit this base.
- **Drive:** the L3 cartridge (below).
- **Not yet measured:**
  - Rod force at the worst transmission angle (36° in the drive, 39° in the coupler): estimated 75 N for 0.2 N·m at
    the proximal joint.
  - The strength of the printed pins.

### L3 cartridge (push-pull drive for the linkage fingers)

![L3](figures/cartridge_L3.png)

L3 drives three linkage fingers with three XL330s, swivels keyed at 0 as in A3. It uses the same palm interface as the
other four: floor clamp, locating pegs, lug notches, and the swivel lock keys at the sector gears.

| Part | What it does |
|---|---|
| Servo | An XL330 lying on its side, horn axis pointing out toward its finger. The three servos cross at the palm centre, so each sits at its own height (horn axes at z -40.6, -61.6 and -82.6). |
| Crank disc | Printed, on the horn with the servo's own M2 horn screws. Its printed Ø3 pin is 5.5 mm off centre. |
| Pusher | One printed part: a clamp block on the end of the finger's push rod, a 4 × 4 mm column, and a yoke block. The crank pin rides in the yoke's slot (a scotch yoke), so ±40° of crank gives the finger's 7.1 mm of rod travel. |
| Clamp | One M3 × 16 screw across a slit in the clamp block pinches the rod. The screw head faces the palm's coupler window, so it can be tightened and loosened from outside during a swap. |
| Cradle | Built into the cartridge frame: two side walls the servo screws to, plates with a guide box round the yoke, and a square hole that guides the column. Brackets tie each cradle to the frame post beside it. |

Checked with three linkage fingers on the palm (`linkfinger.py`): no cartridge part touches anything over the whole
stroke, the lug sweep is clear, and the keys engage all three sector gears. The shared deep palm brings the offline L3 mass estimate to about 280 g.

**Stroke limit.** With an empty hand, the coupled fingers' tips meet at about 14° of proximal flexion (crank 29°), and
full travel would drive them into each other and into the palm. Run the servos in current-based position mode, with a
current limit, so a finger stops when it meets the object or another finger. Never command full travel on an empty
hand.

**Swap.** Swaps work like the other cartridges, except that the finger's rod replaces the tendon coupler: loosen the
three clamp screws through the windows, lift the palm off, fit the other cartridge, and tighten the screws with the
fingers straight. L3 keeps the swivels keyed, so the rods never turn in their clamps. A version with swivel servos
would need a rotating joint at the clamp.

**Print** (`out/print/L3/`):
- **Cage:** floor down, with tree supports under the cradles.
- **Pushers:** yoke end down. There are three lengths: finger 0's is shortest, finger 2's longest.
- **Crank discs:** on edge with a brim, so the printed pin lies along the layers.

Hardware: 3 × XL330 with their own screws, and 3 × M3 × 16 screws and nuts for the clamps.

**VERIFY:** the M2 mounting holes on the XL330's side faces. The cradle walls have no screw holes yet; add them once
the positions are checked against the ROBOTIS drawing.

### L3S cartridge (STS3215)

![L3S assembly and drive](figures/cartridge_L3S.png)

L3S drives three linkage fingers with three 12 V FEETECH STS3215 servos. The swivel keys hold the fingers at 0°.
The vertical servo cases are stacked with shaft axes at z = −44, −93 and −142 mm. The shared palm has a Ø86 mm
outside diameter and a floor at z = −188 mm. It is 201 mm from the palm face to the bottom of the ISO mount spigot,
or 304 mm from the spigot to the straight fingertips. The straight-hand envelope fits within a Ø94.4 mm
cylinder. The four tendon cartridges and L3 use the same deep shell and floor. Internal webs anchor the locating
bosses to the shell while retaining the peg positions and mating geometry.

| Part | Qty | Details |
|---|---:|---|
| Cage | 1 | Shared locating plate and swivel keys, rear servo brackets, and radially open column guides. |
| STS3215 | 3 | 12 V, 30 kg·cm. Fit each with the supplied mounting screws and give each a unique bus ID. |
| Crank | 3 | Printed 25T hub, 5.5 mm crank radius, and Ø5.5 mm yoke pin. Use the servo's M3 × 6 horn retention screw. |
| Pusher | 3 | One per tier. The slotted yoke moves the guided column and the M3 × 16 rod clamp. |
| Guide retainer | 9 | One, three and five for the three columns. Each takes one M3 × 16 screw and captive M3 nut. |
| Steel rod | 3 | Ø2 × 35.13 mm, cut and deburred from 304 stainless stock. Both ends are clamped. |
| Linkage fingers and pads | 3 sets | Steel K pivot, print-in-place slider/drive link, printed swivel gear and separate TPU pads. |
| MR105ZZ swivel bearings | 3 | 5 × 10 × 4 mm, one per installed finger. |
| M3 × 16 screws and M3 nuts | 27 sets | Includes finger hardware, both sets of rod clamps, retainers, and shared frame clamps. Shorten the three K screws to 7.0 mm. |

The 7.08 mm slider travel puts the crank at −33.24° to +47.63°. Straight is +40°. The torque and force figures are
quasi-static virtual-work estimates with 0.35 N·m proximal and 0.2275 N·m distal joint loads.

| Check | Calculated | Limit |
|---|---:|---:|
| Peak / stroke-mean crank torque | 0.953 / 0.718 N·m | 1.176 N·m peak |
| Peak crank speed for the swing segment | 108.62°/s | 135°/s |
| Peak / stroke-mean rod force | 214.35 / 146.26 N | |
| Peak steel rod axial stress | 68.23 MPa | 70 MPa |
| Peak printed B0 / D / S / crank pin shear | 10.29 / 10.29 / 13.08 / 9.02 MPa | 15 MPa each |
| Peak steel K screw shear | 44.47 MPa | 100 MPa assumed for the check |
| Three servos at stall | 8.10 A | 10 A |

**Print.** Run the following commands from `cad`. The STL and six 3MF plates go into `out/print/L3S/`. Each plate
fits a 256 × 256 mm bed. Use PETG at 0.16 mm, four walls, 40% gyroid, and tree supports touching the bed only.
Print the cage floor down, pushers yoke down, and crank discs on edge with a brim. Keep the print-in-place
driver as one object. Print the separate pad plate in TPU 95A.

```bash
../.venv/bin/python l3s_margins.py
../.venv/bin/python l3s_check.py --export
../.venv/bin/python export_fusion_defaults.py L3S
```

In an existing Fusion document, set `Z_FLOOR` to `Z_P_BOT - FLOOR_T - 90 mm` before rebuilding. The Fusion
script keeps existing document parameters. New documents get the exported seed.

**Assembly and swap.**

1. With the palm off and the cage empty, install the servos from the top tier down. Start each servo about 4 mm
   below its seat and 4 mm toward the open side of the bracket. Slide it inward, lift it, then shift it across
   onto the rear bracket and fasten it. Keep the plugs accessible.
2. Fit the cranks at their straight index and insert the pushers radially into the open guides. Install the
   retainer screws and check that each column slides freely. Route the daisy-chain leads away from the crank pins.
3. Build and straighten the three linkage fingers. Feed the steel rods through the hollow swivel shafts.
4. Lower the palm onto the cage with each pusher clamp open. Align the two locating pegs and engage the three
   swivel keys. Secure the floor from below. Put each crank at its straight index and tighten the rod clamp
   through its palm window with the finger straight.
5. For a swap, loosen all three pusher clamps through the windows and remove the floor clamps before lifting
   the palm from the cartridge. Re-index the cranks and check free travel after reassembly.

**Stroke limit.** The empty-hand fingertips meet at about 14° proximal flexion, near 29° at the crank. Keep the
first unloaded motion short of contact. Apply the 35% crank torque limit at startup and approach the calibrated
straight position slowly, monitoring feedback. The bench script in `../hw/sts3215_bench.py` uses the FE-URT-1
and FEETECH's `ftservo-python-sdk`. Register 48 sets the RAM torque limit in 0.1% increments.

**VERIFY on the bench.**

- Check the delivered FEETECH model suffix, rear mounting-hole centres and seating plane, front offsets, and
  mating of the 25T hub and M3 × 6 retention screw. The hole centres and shaft-to-end offset were scaled from the
  drawing. Check the mounting screw engagement, retention head clearance, and spline backlash on one drive first.
- Check the two rod clamps for slip and inspect the printed yoke pin and guide retainers with load applied. The CAD
  evidence covers collision and static margins. Check accelerated motion, repeated loaded cycles, and servo heat.
- Pass a hex driver through all three windows and verify bus plug access and lead length before installing the palm.
  CAD screw head clearance is 0.45 mm laterally and 0.40 mm vertically at the tight ends of the stroke.

[FEETECH mechanical drawing](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/images/drawing.webp)
· [FEETECH STS memory table](https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/)
· [FEETECH Python SDK](https://github.com/ftservo/FTServo_Python)

## The design (v0.2)

| Part | What it is |
|---|---|
| Palm | Ø86 printed shell with a 6 mm face plate. It has **12 bearing stations every 30°** at r = 35 mm (MR105 bearing). Radial-3 uses 90/210/330°; thumb-opposed layouts use the same ring. |
| Finger | Base carriage (hollow Ø5 swivel shaft with the tendon inside, collar, clevis), plus 45 mm proximal and 35 mm distal links. Joints are M3 × 16 socket-head screws with captive nuts. Links are 14 × 14 mm with 2 mm silicone pads on the palmar face. Tendon channels sit 4.0 / 2.6 mm palmar of the pins (ratio 0.65, as in the simulation). |
| Swivel drive | m0.5 gears, 30T:30T (1:1). The finger gear is a **sector** facing inward, so nothing reaches the palm wall. |
| Cartridges | Four interchangeable printed frames (floor, interface plate, 3 posts, tier plates) that carry the motors. See [Cartridges](#cartridges). |
| Mount | Ø86 × 8 plate with 4 × M6 holes on a Ø50 circle and a Ø31.5 spigot, matching the arm's tool flange. It also has 3 M3 clamp-screw holes outside the flange and a printed orientation pin. |

### Why it is built this way

- **Palm Ø86, not Ø80.** With swivel axes at r = 35 mm (the radius the simulation needs so straight fingers clear a 54 mm
  ball), the finger gear hubs and links already overhang an Ø80 palm.
- **Finger gear is a sector.**
- **Proximal joints rest 17° open.** This is the spring rest angle, from the gait screen. Since v0.2 a printed stop holds
  them there, preloaded by the O-ring. The simulation instead has a spring centred at -17° and a limit at -23°, so near
  rest the hardware is stiffer than the simulation until the joint leaves the stop.
- **O-rings, not torsion springs (v0.2).** There is no room for a torsion spring on the 16 mm pin in a 14 mm link.
- **Mount Ø86, not Ø63 (v0.2).** The clamp screws sit outside the arm flange, so they can be reached from below while the hand
  is on the arm.

### VERIFY before printing

- XL330 horn position along the case (`HORN_END`, estimated at 10 mm). Check it against the Robotis drawing.
- MR105ZZ stock and fit.
- O-ring stiffness on the real fingers (see [Elastic return](#elastic-return)).
- Printed hole fits for the joint screws (`PIN_RUN`, `PIN_CLR`) and the nut pockets (`NUT_AF`) on your printer. Print one
  base first and test-fit a screw and nut.
- The XL330 mounting screws on the A4 ring servo (it hangs from the interface plate by its horn-end face) and on the A1
  servo.
- The ring servo's torque margin in A4. The servo drives three swivels at a 1.22 swivel-to-servo ratio, so it sees
  3.7 times the per-finger swivel torque. At stall that leaves about 0.14 N·m per finger, against 0.52 N·m in A6.
- Gear teeth are not modelled (gears are pitch-circle discs), and neither are the lock-key teeth. The real key is the
  pinion tooth form at the swivel-0 mesh.

## Cartridges

![cartridges](cartridges.png)

The hardware ablation runs A6, A4, A3 and A1 on one palm, one set of fingers and one set of tendons. Only the cartridge
changes, so differences in κ and rotation rate come from the coupling, not from a different hand. Every cartridge is
built on the same frame (`_frame` and `_frame_finish` in `extrahand_geometry.py`), so the interface is shared by
construction. `preview.py` also checks it on the built geometry.

### The shared interface

| Feature | Where | What it does |
|---|---|---|
| Floor clamp | 3 × M3 at r = 37, at finger angle + 60° (30°, 150°, 270°) | The screws come up from below, through the mount rim and the cartridge floor, into M3 nuts slid into 3 lugs at the bottom of the palm shell. No inserts or soldering iron needed. They clamp the floor between the mount and the palm. |
| Lug notches | Same angles, through every plate | The lugs slide past the cartridge when the palm is lowered on. |
| Locating pegs | 2 × Ø3 at r = 37, at 60° and 180° | They are printed on bosses under the palm plate and enter holes in the interface plate. They set the cartridge's position under the gear layer, which sets the gear mesh. The pair is asymmetric, so the palm fits one way only. |
| Orientation pin | Printed on the mount at r = 37, 0° | It enters a hole in the floor, so the hand goes on the arm one way only. |
| Interface plate | Top at z = -12, 3 mm thick | The top plate of every cartridge, just under the gear layer. |
| Tendon couplers | On each swivel axis, at z = -22 (`Z_CPL`) | A keyhole clip on the cartridge's leader line. The palm tendon ends in a crimp bead that hooks into it. A Ø6 passage in the interface plate lets the coupler come up for hooking. |
| Swivel engagement | Each sector's pitch point on the inward ray (r = 27.5), gear layer | A6 puts a pinion here, A4 the ring gear, and A3 and A1 a lock key. |

| Cartridge | Flexion | Swivel |
|---|---|---|
| **A6** | 3 servos, ratchet spools, tier P | 3 servos with 30T pinions (1:1), tier S |
| **A4** | Same as A6 | 1 servo with a 20T pinion drives a ring gear on a Ø3 axle. The ring has 60T on the drive side and 110T on the finger side. The 110T teeth mesh all three sectors where the A6 pinions would, so the swivels turn together and the same way. Swivel = 1.22 × servo angle. The servo lies tangentially between two fingers, hangs from the interface plate and is held by side cheeks. |
| **A3** | Same as A6 | Locked at 0 by a toothed key at each finger. The keys stand on the interface plate in the pinion's place. Their teeth are the pinion's teeth at the swivel-0 mesh, printed with no backlash and chamfered at the top so they find the sector's tooth gaps as the palm goes on. Nothing has to hold position: the swivel is held rigidly, which should help the grip. |
| **A1** | 1 servo with a ratchet spool at the palm centre, in the same pocket, spool and idler arrangement as the others. Its line runs up the palm axis to a Y-shaped whiffletree yoke. Each yoke corner carries a short leader to that finger's coupler. The yoke tilts freely, so the three tendons share the force equally, and the spool line moves by their mean excursion. The yoke has 13 mm of travel; full curl needs about 11 mm. | Keyed, as in A3 |

### Palm changes (made once, needed for all four)

1. **Coupler windows** (12 × 14 mm, one in the shell at each finger). The tendons stay in the fingers, so they have to be
   unhooked from the cartridge during a swap. The couplers sit inside the shell, 5.5 mm from the wall, and the windows
   let you reach them with tweezers or a fingertip. Without the windows, every swap would mean re-threading the tendons
   through the fingers.
2. **3 clamp lugs** at the bottom of the shell, and a **Ø86 mount** with the screw holes outside the arm flange. The v0.1
   cage had no fixing. With this layout the screws sit at the one radius that clears both the flange and every
   cartridge's servos, and they can be reached from below with the hand on the arm. The mount itself never comes off.
3. **2 printed locating pegs** under the palm plate. These locate the interface plate to about ±0.1 mm (printed peg in a printed hole). The spigot fit in the
   shell is too loose (0.3 mm) to hold an m0.5 mesh.

The finger bases are unchanged. The lock keys and the ring engage the existing sector teeth, so the sector gears need no
lock holes.

### Swapping a cartridge (hand on the arm or the bench stand)

1. Power on. Send the swivels to 0 and pay each spool out by 15 mm of slack (in A1, the one spool).
2. Fit the three zero clips (`zero_clip`, printed tool). Each clip grips one finger's clevis bridge and pegs into the
   unused stations either side of it. This holds the swivels at 0 while the cartridge is out.
3. Through each window, unhook the tendon's crimp bead from its coupler. Power off and unplug the bus at the cable exit.
4. Undo the 3 M3 clamp screws from below. Lift the palm, with the fingers and tendons, straight up off the cartridge.
5. Lift the old cartridge off the mount. Put the new one on; the orientation pin lets it go on one way only.
6. Pull the three couplers up through their interface-plate passages, which the leader slack allows. Hold the palm just
   above the cartridge and hook each bead into its coupler.
7. Lower the palm. The lugs pass through the notches and the pegs engage. The pinions, ring or lock keys slide into the
   sector teeth axially; this works because the clips hold the sectors at 0.
8. Fit the 3 clamp screws. Plug in the bus. Run the re-tensioning procedure below, then remove the clips (A6 and A4 only
   after step 1 of that procedure).

### Re-tensioning and calibration after every swap

Assembly sets three things, and each is made repeatable by a fixed reference that does not depend on reassembly:

- **Tendon length on the palm side.** Fixed: the crimp bead is set once per finger and never touched.
- **Leader length on the cartridge side.** Fixed per cartridge, and taken up mechanically by the ratchet spool. Each
  spool is a drum on a 36-tooth face ratchet over a hub on the servo horn, held by an M2 screw and spring washer, the
  ORCA-style tensioner. Turning the drum by hand clicks it round in 10° steps (0.87 mm of tendon).
- **Servo zero.** Set by stall calibration against a geometric stop, so it is the same after every swap.

Procedure, the same script for every cartridge:

1. **Swivel zero (A6, A4).** With the zero clips on, read each swivel servo's position and store it as its offset. Then
   remove the clips. A3 and A1 skip this: the keys set swivel 0.
2. **Take up slack.** Click each drum (A1: the one drum) until its leader just stops sagging. Stop at the first click
   that tightens it; do not pull the finger.
3. **Closed stall.** Wind all spools together in current-based position mode at a low current limit (start at about
   60 mA). Wind until they stall with the three fingertips touching at the centre: the 60°/60° contact the preview
   reports. That pose depends only on finger geometry and swivel 0, not on the coupler. Record the stall angle of each
   spool.
4. **Set the zero.** Spool zero = stall angle − the spool angle for the tendon excursion from open rest to that contact,
   which is computed once from the CAD (moment arms 4.0 and 2.6 mm, Ø10 drum).
5. **Check.** If a spool's stall angle is more than one ratchet click from its value at the previous calibration, click
   the drum and repeat step 3. This keeps the mechanical take-up the same from swap to swap, within one click. Log the
   offsets with the run, so κ measurements can be traced to a calibration.

A1 has one spool, so step 3 gives one stall angle. The yoke absorbs differences between the three crimp lengths by
tilting. With the fingers closed, check through the windows that the yoke corners are within about 2 mm of level. If
they are not, a bead was crimped short: re-crimp it rather than tuning the cartridge.

### Parts per cartridge

| | A6 | A4 | A3 | A1 |
|---|---|---|---|---|
| XL330-M288-T | 6 (3 swivel + 3 flexion) | 4 (1 ring + 3 flexion) | 3 (flexion) | 1 |
| Gears | 3 × 30T pinion | 1 ring (110T + 60T, one print) + 1 × 20T pinion | none | none |
| Swivel lock | none | none | 3 lock keys (part of the frame) | 3 lock keys (part of the frame) |
| Spools | 3 ratchet hubs + drums | 3 | 3 | 1 |
| Idlers | 3 | 3 | 3 | 1 |
| Whiffletree | none | none | none | Yoke + 1 line |
| Couplers + leaders | 3 | 3 | 3 | 3 |
| Other | Tier S ledge plate | Ring axle: 1 × M3 × 10 screw, threaded from below into the centre boss; side cheeks | none | none |
| Hand mass | 285 g | 260 g | 224 g | 190 g |

The palm, fingers, tendons with crimp beads, mount, 3 M3 clamp screws with 3 nuts and 3 zero clips are common to all four
cartridges.


## Next

- A4c clutch cartridge, on the same interface.
- `fusion_import.py`: Fusion exports → MuJoCo model with the real meshes, replacing the parametric primitives in the
  simulation.
- The coupler and ratchet part drawings, and the bench calibration script.

### L3S service enclosure

The original L3S cage, pushers, fingers and motor retention carry over. The alternate palm shell has three
bolt-on motor hatches, three covered clamp-tool windows, an internal cable channel and a raised rear cable
entry. The new shell replaces the baseline palm shell. It uses the existing cartridge and mount plate.
Transparent PETG can be used for the shell and hatches.

Run `../.venv/bin/python l3s_service.py` from `cad/` to generate the STLs, two 3MF plates and assembly GLB under
`out/print/L3S_Service/`. Print the shell palm-face down, curved hatches on their ends with a brim, and the flat
cable cover on its outer face. The covers use M3 hardware. Use captive hardware or locking nuts on the curved
hatches and short screws with matching inserts in the raised port. Verify final screw and insert lengths with
the printed parts. Use the raised plate for a laced, strain-relieved low-voltage pigtail with a matching grommet.
Check the cable branch routing and plug clearance on the real servos.

The CAD check sweeps the original bare-servo insertion path through each open hatch and checks the new
housing and modeled hardware at five linkage poses. For service, unplug power and remove the affected
drive crank and hardware as needed. The checked access path moves radially inward, then lifts 4 mm
and shifts tangentially 4 mm. Original L3S motors still use their retained screw mounts.

### Common 3–6 motor chassis study

The common chassis has six straight slide bays on alternating hex faces, internal wire channels, two endcaps,
and a replaceable power-inlet panel. The six bays share a servo-carrier profile. The tentative panel footprint
is 162 mm across flats, with 119 mm overall height from the palm face to the bottom of the base. The palm face
and finger station positions are derived from L3S. This is a separate chassis and drivetrain layout.

| Active motors | Flexion motors | Swivel motors | Spare swivel bays |
| --- | ---: | ---: | ---: |
| 3 | 3 | 0 | 3 indexed locks |
| 4 | 3 | 1 | 2 indexed locks |
| 5 | 3 | 2 | 1 indexed lock |
| 6 | 3 | 3 | 0 |

Fixed shaft and pinion envelopes stay in place in every configuration. Each inactive swivel needs an indexed
mechanical lock. Run each station choice for the 4- and 5-motor cases when testing count alone. Use equal-mass
dummies if mass is part of the measurement. The packaging check includes every station combination and the
49 mm insertion path for all six motor carriers. Run `../.venv/bin/python modular_motor_bays.py` from `cad/` to
write the prototype shell, carriers, a rail fit gauge, power plates and four configuration GLBs.

The common chassis is a packaging prototype. The GLB drive shafts, bevel stages, pinions and bidirectional
rotating push-rod couplings are reserved envelopes. Final gear teeth, keyed transfer and lock components,
shaft support, the thrust-rated rod coupling, cable connectors and closed-case load/heat testing are still
required before powering the common chassis. The pocket under the swivel sector holds the offset right-angle
drive, so the horizontal input clears the rotating push rod. The existing simplified sector needs real
mating teeth for that drive. Check physical rail fit with the small gauge first.

**Power.** Keep the inlet plate replaceable. The proposed 12 V reference has a blank and an XT60E-M test plate.
Use a keyed panel suited to the actual source and distinct connectors for different voltages. Wire through a
fused distribution harness of appropriate rating to individual servo branches. Keep the controller and bus
signals on their correct rails with a common ground as specified by the controller manufacturer. Plugging in
the supply powers the system. Motion still requires a configured controller; a standalone controller requires
its own regulated logic rail and startup procedure. Switch off before exchanging motor modules.

The observed 5 V / 4 A setup supplies up to 20 W. Confirm the voltage at the servo rail and input current over
the intended load and motor count before using it as a test condition. At FEETECH's 12 V reference, the
simultaneous-stall sizing bounds for 3, 4, 5 and 6 ST-3215-C018 servos are 8.1, 10.8, 13.5 and 16.2 A
respectively. Those are supply-sizing bounds, not expected operating currents or 5 V measurements.
[FEETECH model specifications](https://ftservo.github.io/ftservo-wiki/en/products/models/st-3215-c018/main/) ·
[AMASS XT60E-M drawing](https://probots.co.in/technical_data/connectors/ProbotsXT60EMalePanelMountConnectorDatasheet.pdf)
