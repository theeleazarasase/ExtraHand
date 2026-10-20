# extraHand

A 3-finger underactuated robot hand built to answer one question: what is the least actuation a hand needs to rotate an
object continuously in-hand, palm down?

- **Fingers:** three identical, at 120° on a 12-station palm. Each has a ±40° swivel and two tendon-driven flexion joints.
- **Actuation:** in swappable cartridges, so the same fingers run with 6, 4, 3 or 1 motors.

| Folder | What is in it |
|---|---|
| `docs/` | `research-pipeline.md` (design and research plan) and `extraHand_brief.docx` (2-page brief, 3-week exploration) |
| `analysis/` | Quasi-static feasibility screen (thumb vs radial, per-cartridge actuation rank) |
| `cad/` | Parametric Fusion 360 master model + offline preview and checks; see `cad/README.md` |
| `sim/` | MuJoCo model (10 actuation designs), rank test, gymnasium rotation env, scripted-gait screen; see `sim/README.md` |

Also in `docs/`: `CORL_PLATFORM_PLAN.md` (the platform plan) and `PROOFS.md` (the theory, incl. the rank-test condition).

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
cd cad && ../.venv/bin/python preview.py     # CAD preview + interference check
cd ../sim && ../.venv/bin/python extrahand_rank.py   # rank test
```
