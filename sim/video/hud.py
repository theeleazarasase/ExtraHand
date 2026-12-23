"""Clear-glass overlay on raw/ frames, then the MP4.   hud.py still 60,215    hud.py all"""
import os, sys, json, subprocess, numpy as np; from multiprocessing import Pool; from PIL import Image, ImageDraw, ImageFilter, ImageFont
H = os.path.dirname(os.path.abspath(__file__)); M = json.load(open(H + "/motion.json")); AN = json.load(open(H + "/anchors.json")); FR = {k: r["frames"] for k, r in M["hands"].items()}; NF = len(FR["3"]); OBJ = [o["n"] for o in M["objs"]]
INK, INK2, BLUE, GREEN, TRACK = (29, 29, 31), (84, 90, 102), (10, 90, 214), (28, 130, 72), (208, 215, 226)
SF, NY = "/System/Library/Fonts/SFNS.ttf", "/System/Library/Fonts/NewYork.ttf"
def font(p, s, v):
    f = ImageFont.truetype(p, s)
    try: f.set_variation_by_name(v)
    except Exception: pass
    return f
FT = dict(t=font(NY, 30, "Semibold"), b=font(SF, 19, "Medium"), h=font(SF, 27, "Semibold"), s=font(SF, 17, "Regular"), n=font(SF, 18, "Semibold"), tag=font(NY, 25, "Semibold"))
F = {}
for k in "34": a = np.array([f["F"] for f in FR[k]]); p = np.pad(a, ((3, 3), (0, 0)), "edge"); F[k] = sum(p[i:i + len(a)] for i in range(7)) / 7
FMAX = 15.
SAY = dict(ready="Ready", move="Move to the {}", lower="Lower over the {}", close="Close on the {}", grip="Hold the {}", lift="Lift the {}", carry="Carry the {}", place="Place the {}", open="Let go of the {}", clear="Back away", done="All three placed")
def glass(img, box, r=24):
    x0, y0, x1, y1 = box; pad = 40; reg = (max(0, x0 - pad), max(0, y0 - pad), min(img.width, x1 + pad), min(img.height, y1 + pad)); c = img.crop(reg); ox, oy = reg[:2]; q = (x0 - ox, y0 - oy, x1 - ox, y1 - oy)
    sh = Image.new("L", c.size, 0); ImageDraw.Draw(sh).rounded_rectangle((q[0], q[1] + 6, q[2], q[3] + 6), r, fill=60); sh = sh.filter(ImageFilter.GaussianBlur(14)); back = c.crop(q).filter(ImageFilter.GaussianBlur(18)); c.paste(Image.new("RGB", c.size, (20, 32, 56)), (0, 0), sh)
    back = Image.blend(back, Image.new("RGB", back.size, (248, 250, 253)), .58); m = Image.new("L", back.size, 0); ImageDraw.Draw(m).rounded_rectangle((0, 0, back.width - 1, back.height - 1), r, fill=255); c.paste(back, q[:2], m)
    ov = Image.new("RGBA", c.size, (0, 0, 0, 0)); d = ImageDraw.Draw(ov); d.rounded_rectangle((q[0] - 1, q[1] - 1, q[2], q[3]), r, outline=(30, 50, 90, 50), width=1); d.rounded_rectangle((q[0], q[1], q[2] - 1, q[3] - 1), r, outline=(255, 255, 255, 220), width=2); c.paste(ov, (0, 0), ov); img.paste(c, reg[:2])
def bar(d, x, y, w, h, f, col): d.rounded_rectangle((x, y, x + w, y + h), h // 2, fill=TRACK); (f > .01) and d.rounded_rectangle((x, y, x + max(h, int(w * min(1, f))), y + h), h // 2, fill=col)
def draw(i, img):
    f = FR["3"][i]
    for k, nm in (("3", "V2"), ("4", "V3")):                                                # name tag beside each hand
        ax, ay = AN[i][k]; w = 72; x = int(ax) + 96; y = max(14, int(ay) - 4); glass(img, (x, y, x + w, y + 44), 22); ImageDraw.Draw(img).text((x + w / 2, y + 21), nm, font=FT["tag"], fill=INK, anchor="mm")
    for k, nm, x0 in (("3", "V2, three motors", 36), ("4", "V3, four motors", 1284)):
        glass(img, (x0, 890, x0 + 600, 1052)); d = ImageDraw.Draw(img); d.text((x0 + 24, 904), nm, font=FT["t"], fill=INK); d.text((x0 + 24, 942), "Grip force", font=FT["s"], fill=INK2); n = int(k); hh = 21 if n == 4 else 24
        for j in range(n): y = (962 if n == 4 else 966) + j * hh; v = F[k][i][j]; d.text((x0 + 24, y - 2), f"{j + 1}", font=FT["s"], fill=INK2); bar(d, x0 + 44, y + 3, 150, 10, v / FMAX, BLUE); d.text((x0 + 206, y - 2), f"{v:.1f} N", font=FT["s"], fill=INK)
        for j, o in enumerate(OBJ):
            y = 948 + j * 32; done = f["k"] > j or (f["k"] == j and f["ph"] in ("clear", "done")); held = f["k"] == j and f["ph"] in ("grip", "lift", "carry", "place"); e = M["hands"][k]["err_mm"][j]
            d.text((x0 + 330, y), o.capitalize(), font=FT["n"], fill=INK); d.text((x0 + 392, y), ("placed, centered" if e < .05 else f"placed, {e:.1f} mm off") if done else "holding" if held else "letting go" if f["k"] == j and f["ph"] == "open" else "waiting", font=FT["b"], fill=GREEN if done else BLUE if held else INK2)
    glass(img, (656, 890, 1264, 1052)); d = ImageDraw.Draw(img); d.text((960, 925), SAY[f["ph"]].format(OBJ[f["k"]]), font=FT["h"], fill=INK, anchor="mm"); t1 = sum(s for _, s in M["seg"])
    for j, o in enumerate(OBJ): fr = np.clip((f["t"] - M["start"] - j * t1) / t1, 0, 1); x = 686 + j * 186; bar(d, x, 960, 174, 10, fr, GREEN if fr >= 1 else BLUE)
    d.text((960, 995), "MuJoCo physics, both hands at the same speed and torque limit", font=FT["s"], fill=INK2, anchor="mm"); d.text((960, 1021), "An ideal stage moves each hand. Neither hand is built yet.", font=FT["s"], fill=INK2, anchor="mm"); return img
def still(i): draw(i, Image.open(f"{H}/stills/s_{i:04d}.png").convert("RGB")).save(f"{H}/stills/h_{i:04d}.png")
def one(i): return draw(i, Image.open(f"{H}/raw/f_{i:04d}.png").convert("RGB")).tobytes()
if __name__ == "__main__":
    if sys.argv[1] == "still": [still(int(i)) for i in sys.argv[2].split(",")]
    else:                                                                                  # frames go straight to ffmpeg, nothing extra on disk
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", "30", "-i", "-", "-c:v", "libx264", "-crf", "17", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", H + "/extraHand_V2_V3_pick_and_place.mp4"], stdin=subprocess.PIPE)
        with Pool(5) as p:
            for b in p.imap(one, range(NF), chunksize=4): ff.stdin.write(b)
        ff.stdin.close(); sys.exit(ff.wait())
