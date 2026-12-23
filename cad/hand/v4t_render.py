"""V4T stills: hero side back core swing explode under"""
import sys, json; from v4t_asm import *; import render as R; from render import SHELL, METAL, RUBBER, anch
R.SUF = "_4T"; SV = "#d6d8dc"; GR = R.SHELL
COLS4 = dict(palm_a=SV, base_a=SV, keeper=SV, horn5=SV, plate5=SV, badge5=SV, palm_b=GR, floor_b=GR, shell=GR, tail=GR, servo5="#1d1d20", brg_top="#b9bcc2", brg_low="#b9bcc2", bolt_m4="#b9bcc2", nut_m4="#b9bcc2", m3_unit="#b9bcc2", m3_floor="#b9bcc2", palm_pad=RUBBER, cable5="#e8842c")
def sh(name, P, eye, look, **k): r = R.render(name, P, eye, look, colors={**COLS4, **k.pop("colors", {})}, **k); json.dump(r, open(os.path.join(R.OUT, name + R.SUF + ".json"), "w"))
Q = Rz(45)
def turned(P, d=45): return {n: m.copy().apply_transform(Rz(d)) for n, m in P.items()}
if __name__ == "__main__":
    for s in sys.argv[1:]:
        if s == "hero": sh(s, turned({**frame(0), **carts(0, 8)}), (380, -480, 150), (0, 0, -20), ang=23, size=(1500, 1900))
        if s == "side": sh(s, turned({**frame(0), **carts(0, 8)}, 0), (0, -640, 30), (0, 0, -20), ang=22, size=(1500, 1900))
        if s == "back": sh(s, turned({**frame(0), **carts(0, 8)}, 20), (420, -430, -190), (0, 0, -40), ang=22, size=(1500, 1800))
        if s == "core": sh(s, turned(frame(0)), (380, -480, 200), (0, 0, -65), ang=17, size=(1500, 1600))
        if s == "explode":
            F = frame(0); Z = dict(palm_pad=92, bolt_m4=78, palm_a=52, brg_top=34, palm_b=20, m3_floor=26, floor_b=2, base_a=-24, brg_low=-62, shell=-46, keeper=-76, nut_m4=-71, horn5=-88, plate5=-104, servo5=-118, tail=-190, badge5=-190, m3_unit=-216)
            P = {n: m.apply_translation((0, 0, Z[n.split(":")[0]])) for n, m in F.items()}; P["badge5"].apply_translation((0, -16, 0)); P = turned(P, 20)
            sh(s, P, (720, -930, 330), (0, 0, -112), ang=21.5, size=(1300, 2300), anchors=anch(P, {k: (k, (0, 0, 0)) for k in ("palm_pad", "palm_a", "brg_top", "palm_b", "floor_b", "base_a", "shell", "brg_low", "keeper", "horn5", "plate5", "servo5", "tail")}))
        if s == "wiring": P = turned({**frame(0), **carts(0, 5), **wires4(0)}, 25); sh(s, P, (330, -430, -330), (0, 0, -52), ang=20, size=(1500, 1500), glass=("shell", "tail", "plate5", "floor_b", "base_a", "pod", "badge", "badge5", "carrier", "palm_b", "palm_a", "keeper"), colors=dict(cable5="#3f86d6", cable1="#e8842c", cable2="#e8842c", cable3="#e8842c", cable0="#3f86d6"), anchors=anch(P, dict(c0=("cable0", (0, 0, 0)), c5=("cable5", (0, 0, 0)), c2=("cable2", (0, 0, 0)), s5=("servo5", (0, 0, 0)))))
        if s == "grasp": b = trimesh.creation.icosphere(5, 27).apply_translation((0, 0, 76)); sh(s, turned({**frame(4), **carts(4, 2), "ball": b}), (380, -480, 150), (0, 0, -20), ang=23, size=(1500, 1900), colors=dict(ball="#e0752d"))
        if s == "ribpad":
            import assembly as AS; F = finger(0); keep = lambda n: n.startswith(("prox", "dist", "coupler", "pin", "cap", "brg", "link", "pad_"))
            L = {n: m.copy().apply_translation((0, 15, 0)) for n, m in F.items() if keep(n)}; G = {f"{n}:r": m.copy().apply_translation((0, -15, 0)) for n, m in F.items() if keep(n)}
            G["pad_dist:r"] = AS.mesh("pad_rib").apply_transform(np.linalg.inv(np.eye(4))).apply_translation((0, -15, 0)); sh(s, {**L, **G}, (-250, -120, 150), (28, 0, 62), ang=16, size=(1500, 1300))
        if s == "swing": sh(s, {**frame(5), **carts(5, 5)}, (0, -1, 640), (0, 0, 0), up=(0, 1, 0), ang=14, size=(1500, 1500))
