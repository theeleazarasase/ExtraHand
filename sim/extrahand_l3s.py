"""
L3S (the hardware build: linkage fingers on three STS3215 servos) next to A3 (tendon fingers, three motors,
swivels locked), on the same palm-down task and the same Go test as extrahand_gaits.py:
  1. grasp: settle on the 54 mm / 75 g sphere, then hold it 5 s; finger angles, servo torque, object sag
  2. shake: hold while the palm is shaken (±3 mm at 3 Hz on each axis in turn, 6 s), as a grasp-retention check
  3. scripted-gait screen with twist/tilt scoring (the A3 gait family; L3S takes it as proximal angle targets)

  python extrahand_l3s.py   -> results_l3s.json, results_l3s.md
"""
import json, numpy as np, mujoco
import extrahand as E
from extrahand_gaits import screen, GO_RATE, MAX_TILT, SECONDS

CFGS = ("A3", "L3S")


def grasp_and_shake(cfg, seconds=5.0, shake=6.0, amp=0.003, hz=3.0):
    m, d, dr = E.settle_grasp(cfg, flex=0.7)
    o = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj"); palm = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "palm")
    a = dr.grasp_action(0.7); p_start = d.xpos[o].copy()
    jq = lambda f, j: d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"{f}_{j}")]]
    for _ in range(int(seconds / m.opt.timestep)): dr.apply(d, a, m.opt.timestep); mujoco.mj_step(m, d)
    hold = dict(prox_deg=float(np.degrees(np.mean([jq(f, "prox") for f in E.FINGERS]))),
                dist_deg=float(np.degrees(np.mean([jq(f, "dist") for f in E.FINGERS]))),
                act_force=[float(x) for x in d.actuator_force], sag_mm=float(1000 * np.linalg.norm(d.xpos[o] - p_start)))
    # shake: move the palm (a mocap-free way: drive the palm body's position through its xpos is not possible,
    # so shake gravity instead: equivalent base acceleration amp*(2*pi*hz)^2 along each axis in turn)
    g0 = m.opt.gravity.copy(); acc = amp * (2 * np.pi * hz) ** 2; rel0 = d.xpos[o] - d.xpos[palm]; held = True; worst = 0.0
    n = int(shake / m.opt.timestep)
    for k in range(n):
        t = k * m.opt.timestep; ax = int(3 * k / n)
        m.opt.gravity[:] = g0; m.opt.gravity[ax] += -acc * np.sin(2 * np.pi * hz * t)
        dr.apply(d, a, m.opt.timestep); mujoco.mj_step(m, d)
        dev = np.linalg.norm((d.xpos[o] - d.xpos[palm]) - rel0); worst = max(worst, dev)
        if dev > 0.03: held = False; break
    m.opt.gravity[:] = g0
    return dict(hold=hold, shake=dict(held=held, worst_mm=float(1000 * worst), peak_acc=float(acc)))


if __name__ == "__main__":
    out = {}
    for cfg in CFGS:
        gs = grasp_and_shake(cfg)
        best, allr, rerun = screen(cfg)
        out[cfg] = dict(motors=E.CONFIGS[cfg]["motors"], **gs,
                        gait=dict(best={k: v for k, v in best.items() if k != "trace"}, go=best["go"],
                                  n_gaits=len(allr), n_dropped=sum(r["dropped"] for r in allr),
                                  n_steady=sum(r["tilt95"] <= MAX_TILT and not r["dropped"] for r in allr),
                                  robust=sum(r["go"] for r in [best] + rerun), n_robust=1 + len(rerun),
                                  fastest_any_tilt=max(([r for r in allr if not r["dropped"]] or allr), key=lambda r: abs(r["rate"]))["rate"]))
        g = out[cfg]["gait"]; b = g["best"]
        print(f"{cfg}: hold prox {gs['hold']['prox_deg']:.1f}° dist {gs['hold']['dist_deg']:.1f}° torque {np.round(gs['hold']['act_force'], 3)} "
              f"sag {gs['hold']['sag_mm']:.1f} mm | shake held {gs['shake']['held']} worst {gs['shake']['worst_mm']:.1f} mm | "
              f"gait best twist {b['rate']:+.3f} rad/s tilt95 {b['tilt95']:.0f}° {'GO' if g['go'] else 'no-go'} "
              f"(steady {g['n_steady']}/{g['n_gaits']}, dropped {g['n_dropped']}) {b['params']}")
    json.dump(out, open("results_l3s.json", "w"), indent=1)
    L = ["## L3S (hardware build) vs A3 (tendon), same task", "",
         "| Design | Fingers | Hold: prox / dist angle | Servo or tendon output | Sag in 5 s | Shake ±3 mm at 3 Hz (1.1 g) | "
         "Best scripted gait: twist rate | Tilt 95th | Steady gaits | **Go** |", "|---|---|---|---|---|---|---|---|---|---|"]
    for cfg, r in out.items():
        h, s, g = r["hold"], r["shake"], r["gait"]; b = g["best"]
        L.append(f"| {cfg} | {'linkage, STS3215' if cfg == 'L3S' else 'tendon'} | {h['prox_deg']:.0f}° / {h['dist_deg']:.0f}° | "
                 f"{', '.join(f'{x:.2f}' for x in h['act_force'])} | {h['sag_mm']:.1f} mm | "
                 f"{'held' if s['held'] else 'dropped'} (worst {s['worst_mm']:.1f} mm) | {b['rate']:+.3f} rad/s | {b['tilt95']:.0f}° | "
                 f"{g['n_steady']}/{g['n_gaits']} | **{'GO' if g['go'] else 'no-go'}** |")
    L += ["", f"Go: |twist rate| ≥ {GO_RATE} rad/s for {SECONDS:.0f} s, no drop, tilt95 ≤ {MAX_TILT:.0f}°. Servo output: L3S proximal "
          "torque (N·m, limit 0.35); A3 tendon command scaled to N·m at the proximal joint."]
    open("results_l3s.md", "w").write("\n".join(L) + "\n"); print("\n".join(L))


def video(cfg="L3S", out=None, fps=30, W=640, H=640):
    """Grasp, hold, then the shake test: close-up side view and a 3/4 view of the whole hand (palm shell translucent) -> media/extrahand_<cfg>_grasp_shake.mp4"""
    import os, subprocess
    from PIL import Image, ImageDraw, ImageFont
    out = out or os.path.join("media", f"extrahand_{cfg}_grasp_shake.mp4"); os.makedirs("media", exist_ok=True)
    m = mujoco.MjModel.from_xml_string(E.build(cfg)); d = mujoco.MjData(m); dr = E.Drive(cfg, m); R = mujoco.Renderer(m, H, W)
    o = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj"); jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "obj_free")
    oq, ov = m.jnt_qposadr[jid], m.jnt_dofadr[jid]; q0 = d.qpos[oq:oq+7].copy(); mujoco.mj_forward(m, d); dr.reset(d)
    try: font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 26); small = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 20)
    except OSError: font = small = ImageFont.load_default()
    cam = lambda az, el, dist: (lambda c: (c.lookat.__setitem__(slice(None), (0, 0, 0.35)), setattr(c, "distance", dist),
                                           setattr(c, "azimuth", az), setattr(c, "elevation", el), c)[-1])(mujoco.MjvCamera())
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{2*W}x{H+90}", "-r", str(fps),
                           "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    per = int(round(1 / (fps * m.opt.timestep))); g0 = m.opt.gravity.copy(); acc = 0.003 * (2 * np.pi * 3) ** 2
    phases = [("open", 1.0), ("close (object pinned)", 1.0), ("hold under gravity", 2.0), ("shake ±3 mm at 3 Hz: x", 2.0),
              ("shake: y", 2.0), ("shake: z", 2.0)]
    t = 0.0
    for name, dur in phases:
        for f in range(int(dur * fps)):
            for _ in range(per):
                cmd = -1.0 if name == "open" else dr.grasp_action(0.7)[0]
                dr.apply(d, np.full(m.nu, cmd), m.opt.timestep); m.opt.gravity[:] = g0
                if name.startswith("shake"):
                    ax = "xyz".index(name[-1]); m.opt.gravity[ax] += -acc * np.sin(2 * np.pi * 3 * t)
                if name in ("open", "close (object pinned)"): d.qpos[oq:oq+7] = q0; d.qvel[ov:ov+6] = 0
                mujoco.mj_step(m, d); t += m.opt.timestep
            R.update_scene(d, cam(150, 12, 0.30)); a = R.render().copy()
            c3 = cam(205, -18, 0.62); c3.lookat[:] = (0, 0, 0.45); R.update_scene(d, c3); b = R.render().copy()
            img = Image.new("RGB", (2 * W, H + 90), (245, 245, 245)); img.paste(Image.fromarray(a), (0, 90)); img.paste(Image.fromarray(b), (W, 90))
            dr_ = ImageDraw.Draw(img)
            dr_.text((16, 12), f"extraHand {cfg} from the CAD: linkage fingers, 3 STS3215 servos (0.35 N·m), 54 mm / 75 g sphere, MuJoCo", fill=(20, 20, 20), font=font)
            dr_.text((16, 52), f"t = {t:4.1f} s    {name}    object offset from start = {1000*np.linalg.norm(d.xpos[o][:3] - np.r_[0, 0, d.xpos[o][2]] ):.1f} mm (xy)", fill=(80, 80, 80), font=small)
            ff.stdin.write(np.asarray(img).tobytes())
    ff.stdin.close(); ff.wait(); R.close(); print("wrote", out)
