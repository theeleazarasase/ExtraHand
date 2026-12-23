"""Simulated servos on a pseudo serial port. hand-driver cannot tell them from real ones: same bytes, same registers.
  python sim/servo_sim.py --fingers 3 --object ball        then: hand-driver run --config config/sim_v2.toml --port /tmp/extrahand-sim
An object hangs between the fingers until they grip it. Type in this window: drop, volts 5, temp 2 70, mute 2, ok, quit"""
import argparse, os, pty, select, struct, sys, time, tty; from servo_model import *
a = argparse.ArgumentParser(); a.add_argument("--fingers", type=int, choices=(3, 4), default=3); a.add_argument("--object", choices=("ball", "cube", "can", "none"), default="ball"); a.add_argument("--servo", help="fitted servos from fit.py"); a.add_argument("--link", default="/tmp/extrahand-sim")
a.add_argument("--zero", help="servo reading with each finger straight, to practice calibration"); a.add_argument("--sign"); a.add_argument("--start", type=float, default=0.); a.add_argument("--view", action="store_true", help="3D window (run with mjpython)"); A = a.parse_args(); N = A.fingers
ZERO = np.array([float(x) for x in A.zero.split(",")]) if A.zero else np.zeros(N); SIGN = np.array([float(x) for x in A.sign.split(",")]) if A.sign else np.ones(N)
H = Hand(N, load_servo(A.servo, N) if A.servo else None, None if A.object == "none" else A.object); H.reset(A.start); mujoco.mj_forward(H.m, H.d)
REG = []
for i in range(N): r = bytearray(256); r[0:2] = 3, 10; r[3:5] = struct.pack("<H", 777); r[5] = i + 1; r[16:18] = struct.pack("<H", 1000); r[48:50] = struct.pack("<H", 1000); r[55] = 1; r[42:44] = struct.pack("<H", 2048); REG.append(r)
heat = np.full(N, 30.); volts = 7.4; force_temp = {}; mute = set(); held = 0.; fell = 0.
sm = lambda v, b: (abs(int(round(v))) & ((1 << b) - 1)) | (1 << b if v < 0 else 0)
def refresh():
    s = ZERO + SIGN * H.deg(); v = SIGN * H.vel(); l = SIGN * H.duty
    for i, r in enumerate(REG): r[56:71] = struct.pack("<HHHBBBBBHH", sm((s[i] + 180) * 4096 / 360, 15), sm(v[i] * 4096 / 360, 15), sm(l[i] * 1000, 10), int(round(volts * 10)), int(force_temp.get(i, heat[i])), 0, 0, int(abs(v[i]) > 1), 0, sm((.05 + 2.4 * abs(l[i])) / .0065, 15))
def written(i, addr, n):
    r = REG[i]
    if addr <= 43 < addr + n: raw = struct.unpack("<H", r[42:44])[0]; H.goal[i] = math.radians(SIGN[i] * (raw * 360 / 4096 - 180 - ZERO[i]))
    sp = struct.unpack("<H", r[46:48])[0]; H.speed[i] = math.radians(sp * 360 / 4096) if sp else 1e3; H.limit[i] = struct.unpack("<H", r[48:50])[0] / 1000; H.on = any(x[40] for x in REG)
who = lambda sid: [i for i, r in enumerate(REG) if r[5] == sid and i not in mute]
def reply(sid, data=b""): b = bytes([sid, len(data) + 2, 0]) + data; os.write(M, b"\xff\xff" + b + bytes([~sum(b) & 255]))
def packet(sid, ins, p):
    if ins == 1: [reply(sid) for _ in who(sid)]
    elif ins == 2: refresh(); [reply(sid, bytes(REG[i][p[0]:p[0] + p[1]])) for i in who(sid)]
    elif ins == 3:
        for i in who(sid):
            if p[0] < 40 and REG[i][55]: reply(sid); continue                                    # permanent settings are locked
            REG[i][p[0]:p[0] + len(p) - 1] = p[1:]; written(i, p[0], len(p) - 1); reply(sid)
    elif ins == 0x82: refresh(); [reply(q, bytes(REG[i][p[0]:p[0] + p[1]])) for q in p[2:] for i in who(q)]
    elif ins == 0x83:
        w = p[1] + 1
        for k in range(2, len(p), w):
            for i in who(p[k]): REG[i][p[0]:p[0] + p[1]] = p[k + 1:k + w]; written(i, p[0], p[1])
M, S = pty.openpty(); tty.setraw(M); tty.setraw(S)
if os.path.islink(A.link): os.remove(A.link)
os.symlink(os.ttyname(S), A.link); print(f"{N} simulated servos on {A.link}, object: {A.object}", flush=True)
buf = bytearray(); t0 = time.perf_counter(); n = 0; view = None; src = [M, 0]; typed = b""
if A.view: import mujoco.viewer; view = mujoco.viewer.launch_passive(H.m, H.d)
if sys.platform == "darwin": import ctypes; ctypes.CDLL(None).pthread_set_qos_class_self_np(0x21, 0)   # time-critical, like the driver
try:
    while True:
        late = time.perf_counter() - t0 - n * DT
        if late > .25: t0 += late; late = 0                                                          # the computer slept: do not race to catch up
        for _ in range(max(0, min(5, int(late / DT)))):                                                # a few steps at a time, so a servo still answers while the physics catches up
            H.step(); n += 1; heat += DT * (.9 * (H.duty / .23) ** 2 - (heat - 30) / 60)
            if H.present:
                if H.pinned: held = held + DT if len(H.touching()) >= 2 else 0.; H.pinned = held < .5
                elif H.slip() > .06: fell += DT; H.pinned = fell > 1. and H.deg().max() < 10; fell = 0. if H.pinned else fell; held = 0.
        if view and n % 8 == 0: view.sync()
        for f in select.select(src, [], [], .001 if late < 6 * DT else 0)[0]:
            if f is M: buf += os.read(M, 4096)
            else:
                got = os.read(0, 1024); typed += got
                if not got: src = [M]
            while b"\n" in typed:
                w, typed = typed.split(b"\n", 1); w = w.decode().split()
                if not w: continue
                if w[0] == "quit": raise KeyboardInterrupt
                if w[0] == "drop": H.pinned = False; H.d.qpos[H.oq + 2] -= .2
                if w[0] == "volts": volts = float(w[1])
                if w[0] == "temp": force_temp[int(w[1]) - 1] = float(w[2])
                if w[0] == "mute": mute.add(int(w[1]) - 1)
                if w[0] == "ok": volts = 7.4; force_temp.clear(); mute.clear()
        while len(buf) >= 6:
            if buf[:2] != b"\xff\xff": del buf[0]; continue
            L = buf[3]
            if len(buf) < 4 + L: break
            b = bytes(buf[:4 + L]); del buf[:4 + L]
            if ~sum(b[2:-1]) & 255 == b[-1]: packet(b[2], b[4], b[5:-1])
except KeyboardInterrupt: pass
finally:
    if os.path.islink(A.link) and os.readlink(A.link) == os.ttyname(S): os.remove(A.link)
