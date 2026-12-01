"""
Record palm-down rotation videos of the extraHand hand with its best scripted gait (results_extrahand_gaits.json;
L3S from results_l3s.json).
Side view and view from below, side by side, with time, twist about the palm normal, and tilt overlaid
(the same metrics as the gait screen).

  python extrahand_video.py [A6 A3 ...] [--seconds 12]   -> media/extrahand_<cfg>_gait.mp4
Needs ffmpeg on PATH. Run extrahand_gaits.py first.
"""
import os, sys, json, subprocess, numpy as np, mujoco
from PIL import Image, ImageDraw, ImageFont
from extrahand import CONFIGS
from extrahand_env import ExtraHandRotateEnv
from extrahand_gaits import gait

HERE = os.path.dirname(os.path.abspath(__file__))
args = [a for a in sys.argv[1:] if not a.startswith("--")]
SECONDS = float(sys.argv[sys.argv.index("--seconds") + 1]) if "--seconds" in sys.argv else 12.0
if "--seconds" in sys.argv: args.remove(sys.argv[sys.argv.index("--seconds") + 1])
cfgs = args or ["A6"]
best = json.load(open(os.path.join(HERE, "results_extrahand_gaits.json")))
if os.path.exists(os.path.join(HERE, "results_l3s.json")):            # L3S (hardware build): extrahand_l3s.py
    best["L3S"] = {"best": json.load(open(os.path.join(HERE, "results_l3s.json")))["L3S"]["gait"]["best"]}
W, H, FPS = 640, 640, 30
try:
    font = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 26)
    small = ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial.ttf", 20)
except OSError:
    font = small = ImageFont.load_default()


def cam(az, el, dist):
    c = mujoco.MjvCamera(); c.lookat[:] = (0, 0, 0.355); c.distance, c.azimuth, c.elevation = dist, az, el
    return c


os.makedirs(os.path.join(HERE, "media"), exist_ok=True)
for cfg in cfgs:
    p = best[cfg]["best"]["params"]
    env = ExtraHandRotateEnv(cfg, max_steps=10**6); env.reset(seed=0); act = gait(cfg, env, p)
    R = mujoco.Renderer(env.m, H, W); steps = max(1, int(round(1 / (FPS * env.dt))))
    fps = 1.0 / (steps * env.dt)                         # real time: one video second = one simulated second
    out = os.path.join(HERE, "media", f"extrahand_{cfg}_gait.mp4")
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{2 * W}x{H + 90}",
                           "-r", f"{fps:.4f}", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22",
                           "-preset", "medium", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    motors = CONFIGS[cfg]["motors"]
    title = f"extraHand {cfg} ({motors} motor{'s' * (motors > 1)}): scripted gait, palm-down 54 mm sphere, MuJoCo"
    k, info, frames = 0, {"twist": 0.0, "tilt": 0.0, "dropped": False}, int(round(SECONDS * fps))
    for f in range(frames):
        for _ in range(steps):
            _, _, term, _, info = env.step(act(k * env.dt)); k += 1
        R.update_scene(env.d, cam(150, 12, 0.30)); side = R.render().copy()
        R.update_scene(env.d, cam(90, 89, 0.24)); below = R.render().copy()
        img = Image.new("RGB", (2 * W, H + 90), (245, 245, 245))
        img.paste(Image.fromarray(side), (0, 90)); img.paste(Image.fromarray(below), (W, 90))
        dr = ImageDraw.Draw(img)
        dr.text((16, 12), title, fill=(20, 20, 20), font=font)
        t = k * env.dt
        dr.text((16, 52), f"t = {t:4.1f} s    twist = {info['twist']:+.2f} rad    tilt = {info['tilt']:4.0f}°    side | below",
                fill=(80, 80, 80), font=small)
        ff.stdin.write(np.asarray(img).tobytes())
        if info.get("dropped"): break
    ff.stdin.close(); ff.wait(); R.close()
    print(f"wrote {os.path.relpath(out, HERE)}: {f + 1} frames, twist {info['twist']:+.2f} rad in {k * env.dt:.1f} s"
          f"{' (DROPPED)' if info.get('dropped') else ''}")
