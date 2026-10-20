"""
Smoke test of ExtraHandFusion.py without Fusion: a stub adsk API (parameters + expression evaluation are real,
everything else is a recording mock) runs the whole script, so Python errors, bad parameter names and broken
expressions show up here instead of in Fusion. It does NOT test Fusion's geometry kernel (preview.py checks shapes).

  ../.venv/bin/python test_fusion_stub.py
"""
import os, sys, re, math, types, tempfile
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
FUS = os.path.join(HERE, "fusion", "ExtraHandFusion")

class Param:
    def __init__(self, name, expr, unit, comment): self.name, self.expression, self.unit, self.comment = name, expr, unit, comment

class Params:
    def __init__(self): self.d = {}
    def itemByName(self, n): return self.d.get(n)
    def add(self, name, expr, unit, comment):
        p = Param(name, expr, unit, comment); self.d[name] = p; p.value = UNITS.evaluateExpression(expr, unit or ""); return p
    @property
    def count(self): return len(self.d)
    def item(self, k): return list(self.d.values())[k]

class Units:
    """Fusion semantics: lengths come back in cm, angles in rad."""
    def mmdeg(self, name):
        p = PARAMS.d[name]
        return p.value * 10 if p.unit == "mm" else (math.degrees(p.value) if p.unit == "deg" else p.value)
    def evaluateExpression(self, expr, unit):
        names = set(re.findall(r"[A-Za-z_]\w*", expr)) - {"mm", "deg"}
        unknown = [n for n in names if n not in PARAMS.d]
        if unknown: raise NameError(f"unknown parameter(s) {unknown} in '{expr}'")
        v = eval(re.sub(r"\b(mm|deg)\b", "", expr), {"__builtins__": {}}, {n: self.mmdeg(n) for n in names})
        return v / 10 if unit == "mm" else (math.radians(v) if unit == "deg" else v)

PARAMS, UNITS = Params(), Units()
CALLS = {"sketches": 0, "extrudes": 0, "combines": 0, "joints": 0, "occurrences": 0}

def component():
    c = mock.MagicMock()
    c.sketches.count = 0; c.bRepBodies.count = 0
    def add_sketch(*a, **k): CALLS["sketches"] += 1; return mock.MagicMock()
    c.sketches.add.side_effect = add_sketch
    def ext_add(*a, **k): CALLS["extrudes"] += 1; return mock.MagicMock()
    c.features.extrudeFeatures.add.side_effect = ext_add
    def comb_add(*a, **k): CALLS["combines"] += 1; return mock.MagicMock()
    c.features.combineFeatures.add.side_effect = comb_add
    return c

def occurrence(comp=None):
    CALLS["occurrences"] += 1; o = mock.MagicMock(); o.component = comp if comp is not None else component()
    return o

def main():
    adsk = types.ModuleType("adsk"); core = mock.MagicMock(); fusion = mock.MagicMock()
    adsk.core, adsk.fusion = core, fusion
    sys.modules.update({"adsk": adsk, "adsk.core": core, "adsk.fusion": fusion})
    core.ValueInput.createByString.side_effect = lambda s: s
    design = mock.MagicMock(); design.userParameters = PARAMS; design.unitsManager = UNITS
    root = design.rootComponent; root.occurrences.count = 0; root.asBuiltJoints.count = 0
    root.occurrences.addNewComponent.side_effect = lambda m: occurrence()
    root.occurrences.addExistingComponent.side_effect = lambda comp, m: occurrence(comp)
    def add_joint(*a, **k): CALLS["joints"] += 1; return mock.MagicMock()
    root.asBuiltJoints.add.side_effect = add_joint
    app = mock.MagicMock(); app.activeProduct = design
    core.Application.get.return_value = app
    fusion.Design.cast.side_effect = lambda x: x

    sys.path.insert(0, FUS)
    import ExtraHandFusion as X
    X.EXPORT = tempfile.mkdtemp(); X.LOG = os.path.join(X.EXPORT, "stub_run.log")
    X.measure_plane_signs = lambda comp: None
    X.stl_export = lambda em, body, path: (open(path, "wb").write(b"\0" * 100) and True)
    X.run(None)
    log = open(X.LOG, encoding="utf-8").read()
    print(log.strip())
    print("calls:", CALLS, "| tagged bodies:", len(X.KINDS))
    assert "FAILED" not in log and "DONE" in log, "script failed (see log above)"
    assert "not added" not in log, "a joint failed"
    print("STUB RUN OK")

if __name__ == "__main__":
    main()
