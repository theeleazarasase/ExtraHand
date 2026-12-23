# extraHand V2, V3 and V4T CAD

CadQuery source for the current hands. `params.py` holds every shared dimension. Nothing here has been printed yet.

| File | Role |
|---|---|
| `params.py` | Geometry and kinematics for V2 (3 fingers) and V3 (4 fingers) |
| `build.py` | Builds the parts into `parts/` (STEP and STL) |
| `v4t.py`, `v4t_asm.py`, `v4t_loads.py` | V4T frame parts (`parts4t/`), assembly and fit checks, loads |
| `assembly.py`, `check.py`, `mesh_check.py`, `pad_check.py`, `door_path.py` | Assembly and fit checks |
| `loads.py` | Hand calculations of stress, saved in `loads.json` |
| `plates.py`, `v4t_plates.py` | Bambu P2S plates in `plates/` |
| `render.py`, `v4t_render.py`, `doc/` | Renders and the PDFs |
| `gauntlet.py` | Glove study, paused |

```bash
python build.py          # needs cadquery, manifold3d and trimesh
./run_all.sh             # every V2 and V3 fit check
python v4t.py && ./run_v4t.sh
```

The two `.sh` files expect a conda environment at `~/miniforge3/envs/cadquery`.

## Printing

PETG for the structure, TPU 95A for the pads, on a Bambu P2S with a 0.4 mm nozzle.

1. `plates/extraHand_P2S_PETG_first_cartridge.3mf`: one cartridge and a fit coupon. Print the coupon alone first and pick the bearing and pin fit.
2. `plates/extraHand_V2_P2S_PETG.3mf` and `plates/extraHand_V2_P2S_TPU95A.3mf`: the full V2.
3. The `V3` and `V4T` files come later.

## Not in the repo

- `renders/` and `plates/stl/` are generated; run `render.py` and `plates.py`.
- `plates.py` and `v4t_plates.py` read the P2S printer settings, and `doc/` reads its page style, from the Wonder 2.0 project in `~/Downloads/Wonder_2.0_Robot`.
- The servo model `parts/servo.step` is adapted from `STS3215_03a.step` in [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (Apache-2.0).
