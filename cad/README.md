# extraHand CAD

The parametric Fusion 360 master model of extraHand. It covers the 12-station palm, three underactuated fingers, the A6
actuation cartridge and the mount for the arm's ISO 9409-1-50 tool flange. It follows the same pattern as the arm's
`ArmV1Fusion` script:
- Fusion is the source of truth.
- A Python file seeds the parameters.
- Every run rebuilds the design from the current parameter values and exports `params.json`, STL and STEP files for the
  simulation side.

![preview](preview.png)

## Files

| File | Role |
|---|---|
| `hand_params.py` | Parameter seed: names, expressions, units and comments. It matches the MuJoCo model (`hand_ablation/trigait.py`). |
| `export_fusion_defaults.py` | Writes `fusion/ExtraHandFusion/extrahand_defaults.json` from the seed. |
| `fusion/ExtraHandFusion/extrahand_geometry.py` | The feature list, written once against a small backend interface. Both Fusion and the preview build from it. |
| `fusion/ExtraHandFusion/ExtraHandFusion.py` | The Fusion script: user parameters, components, joints, exports and the project save. |
| `preview.py` | Offline build with trimesh and manifold. Renders `preview.png`, checks interference at several finger poses, and estimates mass. |
| `test_fusion_stub.py` | Runs the whole Fusion script against a stub API, to catch Python and expression errors without Fusion. |

## Run it in Fusion

1. `cd cad && ../.venv/bin/python export_fusion_defaults.py` (only after changing `hand_params.py`).
2. In Fusion, open **Utilities ▸ Add-Ins ▸ Scripts and Add-Ins**, click **+** and choose `cad/fusion/ExtraHandFusion`, then run
   **ExtraHandFusion**. Use an empty design, or the hand's own design.
3. To change the hand, edit **Modify ▸ Change Parameters** and run the script again. Your edited values are kept.
   - Outputs go to `cad/out/fusion/`: `params.json`, one STL per body per finger, and `extrahand.step`.
   - The script offers to save the design to the Fusion project **extraHand**.
   - The run log is `fusion/ExtraHandFusion/last_run.log`.

## Check it without Fusion

```bash
python3 -m venv .venv && .venv/bin/pip install trimesh manifold3d mujoco matplotlib numpy scipy
cd cad && ../.venv/bin/python preview.py && ../.venv/bin/python test_fusion_stub.py
```

Last preview run (v0.1):
- **Bodies:** 42, all watertight.
- **Interference:** none in the home, open-rest and grasp poses (the 54 mm-ball grasp from the simulation), including
  the grasp with the swivel at ±40°.
- **Expected contact:** curling an empty hand to 60°/60° makes the three fingers meet at the centre. With no object, the
  tendons close until the fingers touch.
- **Mass:** about 270 g, against the 350 g target. That is 151 g of printed structure plus 6 × 18 g servos.
- **Clearances:**
  - Tendon to the swivel servo: 5.0 mm.
  - Servo corner to the palm wall: 3.9 mm.
  - Body height below the palm face, including the spigot: 111 mm.

## The design (v0.1)

| Part | What it is |
|---|---|
| Palm | Ø86 printed shell with a 6 mm face plate. It has **12 bearing stations every 30°** at r = 35 mm (MR105 bearing). Radial-3 uses 90/210/330°; thumb-opposed layouts use the same ring. |
| Finger | Base carriage (hollow Ø5 swivel shaft with the tendon inside, collar, clevis), plus 45 mm proximal and 35 mm distal links. Joints use 3 × 16 dowel pins. Links are 14 × 14 mm with 2 mm silicone pads on the palmar face. Tendon channels sit 4.0 / 2.6 mm palmar of the pins (ratio 0.65, as in the simulation). |
| Swivel drive | m0.5 gears, 30T:30T (1:1). The finger gear is a **sector** facing inward, so nothing reaches the palm wall. |
| A6 cartridge | One printed frame (floor, plates, posts) in two tiers. **Tier S:** 3 swivel XL330 servos with pinions, under the gear layer. **Spool layer:** idlers turn each tendon from the swivel axis to horizontal. **Tier P:** 3 flexion XL330 servos with Ø10 spools. The cartridge drops in from below. |
| Mount | Ø63 × 8 plate with 4 × M6 holes on a Ø50 circle and a Ø31.5 spigot. It matches the arm's tool flange. |

### Changed from the plan

- **Palm Ø80 → Ø86.** With swivel axes at r = 35 mm (the radius the simulation needs so straight fingers clear a 54 mm
  ball), the finger gear hubs and links already overhang an Ø80 palm.
- **Finger gear is a sector.**
- **Proximal joints rest 17° open.** This is the spring rest angle, from the gait screen.

### VERIFY before printing

- XL330 horn position along the case (`HORN_END`, estimated at 10 mm). Check it against the Robotis drawing.
- MR105ZZ stock and fit.
- Torsion-spring seats and pockets are not modelled yet.
- Screw bosses between the shell, cage and mount are not modelled yet.

## Next

- A4 and A3 cartridges: ring gear and swivel lock. A4c clutch cartridge.
- `fusion_import.py`: Fusion exports → MuJoCo model with the real meshes, replacing the parametric primitives in the simulation.
- Torsion-spring seats, screw bosses, and splitting the cage for assembly.
