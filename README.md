# extraHand

A robot hand built from identical finger cartridges, one motor per finger. Each cartridge slides in and out like a drawer with one 2 mm hex key.
One Rust driver is written for both the simulated hand and the real one, and a live twin corrects the simulation from what the hand does.

**Status:** designed and simulated. Assembly and first tests are expected on December 23, 2026. Until a hand has been tested, every number below comes from CAD, calculation or simulation.

![V2 and V3 picking and placing a can, a cube and a ball in MuJoCo](docs/media/extrahand_V2_V3_pick_and_place.gif)

## The hands

| | V2 | V3 | V4T |
|---|---|---|---|
| Motors (FEETECH STS3215) | 3 | 4 | 5 |
| Fingers | 3 | 4 | 4, one pair on a rocking frame |
| Objects held, of 24 | 24 | 24 | |
| Mean force to pull the object out | 12.4 N | 16.3 N | |
| Held with one cartridge missing, of 24 | 10 | 19 | |
| Turns an object in the hand | not reliably | not reliably | in simulation, up to 60° from palm down |
| Next step | **build this one first** | one more cartridge and a new palm, wrist and collar | after V3 |

- **One cartridge for all three.** Finger, motor, housing and pads are shared, so going from V2 to V3 means printing one more cartridge and three frame parts.
- **Linkage, not tendons.** A flat link drives the finger one to one from the servo, and a four-bar makes the fingertip follow.
- **V4T's rotation result is provisional.** Those runs used a mechanism with the same finger spacing and swing, not this exact frame, and pad friction is unmeasured.
- **Pick and place.** V2 and V3 each placed a can, a cube and a ball 5 times out of 5, in all four friction and weight settings tried
  ([`sim/video/check.txt`](sim/video/check.txt)). An ideal stage moves the hand; there is no arm in that simulation.

Design documents: [V2 and V3](cad/hand/extraHand_V2_V3_Design.pdf), [V4T](cad/hand/extraHand_V4T_Design.pdf), [parts list](cad/hand/extraHand_BOM.pdf).

## Sim to real to sim to real

![The live twin: the sim corrects itself from the hand's feedback](docs/media/extrahand_live_twin.gif)

1. The hand moves, and the sim predicts it from the commands alone. A blue ghost shows where they disagree.
2. The hand grips. Where the fingers stop tells the sim how wide the object is.
3. The sim refits its servo numbers and keeps a change only if it also predicts moves it was not fitted to.
4. The corrected sim rehearses the grip and picks the torque for the next round.

Until a hand is built, a simulated stand-in with hidden servo numbers plays the real one. In the run above, prediction error fell from 2.57 to 0.05 degrees
in three rounds. A real hand has play and flex that the model lacks, so expect its error to settle higher.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
cd control && ./loop.sh        # builds the Rust programs, then opens the twin
```

Setup and the steps for the real hand are in [`control/README.md`](control/README.md).

## What is where

| Folder | What is in it |
|---|---|
| `control/` | Rust, Zenoh and Slint control software, the live twin and its tests |
| `cad/hand/` | Current CAD (CadQuery): V2, V3 and V4T, with STEP, STL and Bambu P2S print plates; see [`cad/hand/README.md`](cad/hand/README.md) |
| `sim/v2/`, `sim/v3/`, `sim/video/` | MuJoCo models of the current hands, grasp and gait studies, the pick-and-place video |
| `hw/` | Bench script for the STS3215 servos |
| `cad/`, `sim/`, `analysis/` | The earlier actuation study; see [`cad/README.md`](cad/README.md) and [`sim/README.md`](sim/README.md) |
| `cad/v2_drum_retired/` | First, round V2 body. Not for printing; the simulations still load its finger meshes and dimensions |
| `docs/` | `PROOFS.md`: the theory, including the rank-test condition for continuous rotation |

## The earlier study: how few motors can rotate an object?

The project began with one question: what is the least actuation a hand needs to rotate an object continuously in-hand, palm down? Three identical fingers on a
12-station palm ran with 6, 4, 3 or 1 motors through swappable cartridges. Its lessons, linkage fingers and removable motors, led to the hands above.

![extraHand A6 rotating a sphere palm-down in MuJoCo](docs/media/extrahand_A6_gait.gif)

The six-motor cartridge (A6) runs its best scripted gait in MuJoCo, turning a 54 mm sphere palm-down at **0.59 rad/s about the palm
normal**. Tilt stays at 10° median and 15° at the 95th percentile, and the gait holds on 4 of 5 random starts. Full video:
[`sim/media/extrahand_A6_gait.mp4`](sim/media/extrahand_A6_gait.mp4). Re-render it with `cd sim && ../.venv/bin/python extrahand_video.py A6`.

Under the same twist-and-tilt scoring, no scripted gait for the three-motor tendon cartridge (A3) passes. All ten designs are in
[`sim/results_extrahand_gaits.md`](sim/results_extrahand_gaits.md).

### L3S, simulated from the CAD

![extraHand L3S rotating a sphere palm-down in MuJoCo](docs/media/extrahand_L3S_gait.gif)

L3S was the last cartridge of that study: three linkage fingers on three FEETECH STS3215 servos, with the swivels keyed. The MuJoCo model is
built from the CAD meshes (`sim/export_l3s_cad.py`), with every drive-train pin within 0.013 mm of the CAD kinematics. With three
motors and no swivel, a scripted gait turns the 54 mm sphere at **0.41 rad/s about the palm normal**. Tilt stays at 17° median and 19°
at the 95th percentile, and the gait holds on 5 of 5 random starts. The grasp also holds through a ±3 mm, 3 Hz shake on each axis.
Contact uses convex hulls of the CAD parts and assumed pad friction, so hardware tests will decide it. Details:
[`sim/README.md`](sim/README.md#l3s-the-hardware-build-simulated-from-the-cad-dec-2026) and [`sim/results_l3s.md`](sim/results_l3s.md).

![gait screen](sim/extrahand_gaits.png)

```bash
cd cad && ../.venv/bin/python preview.py     # CAD preview + interference check
cd ../sim && ../.venv/bin/python extrahand_rank.py   # rank test
```
