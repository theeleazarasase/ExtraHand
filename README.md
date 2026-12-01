# extraHand

A 3-finger underactuated robot hand built to answer one question: what is the least actuation a hand needs to rotate an
object continuously in-hand, palm down?

- **Fingers:** three identical, at 120° on a 12-station palm. Each has a ±40° swivel and two tendon-driven flexion joints.
- **Actuation:** in swappable cartridges, so the same fingers run with 6, 4, 3 or 1 motors.

## Demo

![extraHand A6 rotating a sphere palm-down in MuJoCo](docs/media/extrahand_A6_gait.gif)

The six-motor cartridge (A6) runs its best scripted gait in MuJoCo, turning a 54 mm sphere palm-down at **0.59 rad/s about the palm
normal**. Tilt stays at 10° median and 15° at the 95th percentile, and the gait holds on 4 of 5 random starts. Full video:
[`sim/media/extrahand_A6_gait.mp4`](sim/media/extrahand_A6_gait.mp4). Re-render it with `cd sim && ../.venv/bin/python extrahand_video.py A6`.

Under the same twist-and-tilt scoring, no scripted gait for the three-motor cartridge (A3) passes. All ten designs are in
[`sim/results_extrahand_gaits.md`](sim/results_extrahand_gaits.md).

![gait screen](sim/extrahand_gaits.png)

**Hardware:** the prototype is built. Grasp and rotation tests on the real hand come next.

| Folder | What is in it |
|---|---|
| `docs/` | `research-pipeline.md` (design and research plan) and `extraHand_brief.docx` (2-page brief, 3-week exploration) |
| `analysis/` | Quasi-static feasibility screen (thumb vs radial, per-cartridge actuation rank) |
| `cad/` | Parametric Fusion 360 master model + offline preview and checks; see `cad/README.md` |
| `sim/` | MuJoCo model (10 actuation designs), rank test, gymnasium rotation env, scripted-gait screen, `extrahand_video.py`; see `sim/README.md` |

Also in `docs/`: `CORL_PLATFORM_PLAN.md` (the platform plan) and `PROOFS.md` (the theory, incl. the rank-test condition).

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
cd cad && ../.venv/bin/python preview.py     # CAD preview + interference check
cd ../sim && ../.venv/bin/python extrahand_rank.py   # rank test
```
