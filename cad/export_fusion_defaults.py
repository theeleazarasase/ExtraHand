"""Write the Fusion script's parameter seed from hand_params.py.
-> fusion/ExtraHandFusion/extrahand_defaults.json
Once a design exists, its Fusion parameters are the truth; this file only seeds new documents."""
import os, json
import sys
from hand_params import PARAMS, FINGER_ANG, CARTRIDGES, values

LINKAGE_CARTRIDGES = ("L3", "L3S")

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "fusion", "ExtraHandFusion", "extrahand_defaults.json")

if __name__ == "__main__":
    values()                                               # fail here, not in Fusion, if an expression is broken
    shown = sys.argv[1] if len(sys.argv) > 1 else "A6"     # python export_fusion_defaults.py A4  -> Fusion shows A4
    cartridges = CARTRIDGES + LINKAGE_CARTRIDGES
    assert shown in cartridges, f"cartridge must be one of {cartridges}"
    cfg = dict(tag="extrahand", finger_angles_deg=list(FINGER_ANG), cartridge=shown, cartridges=list(cartridges),
               parameters=[dict(name=n, expression=e, unit=u, comment=c) for n, e, u, c in PARAMS])
    json.dump(cfg, open(OUT, "w", encoding="utf-8"), indent=1, ensure_ascii=False)
    print(f"wrote {OUT}: {len(PARAMS)} parameters, cartridge shown: {shown}")
