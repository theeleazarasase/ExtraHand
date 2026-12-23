"""The live twin. Runs beside hand-driver and never touches the servos itself: it sends the driver the same commands a person could.
  python sim/twin.py --config config/v2.toml          (loop.sh starts everything)
Each round of the loop: the real hand moves, the sim predicts the same motion from the commands alone, the difference corrects the sim,
and the corrected sim rehearses the grip and gives the real hand its next torque. A correction is kept only if it also predicts moves it was not fitted to."""
import argparse, json, os, queue, signal, struct, sys, threading, time, tomllib; from concurrent.futures import ProcessPoolExecutor
from servo_model import *; import fit, tune
ROUNDS = 4; LOW, HIGH = -18., -6.                     # free moves stay this far open so they clear anything up to about 60 mm wide between the fingers
MARGIN = 1.5; TORQUES = (.05, .08, .12, .16, .20, .25, .30, .36, .4375); RADII = (.012, .016, .020, .024, .028, .032, .036)
A_MOVES = (((-6, -8, -7), 200., .55), ((-17, -14, -18), 200., .55), ((-9, -17, -11), 60., .6), ((-15, -7, -16), 120., .55), ((-7, -15, -8), 15., 1.0), ((-18, -9, -13), 200., .55)); B_MOVES = (((-8, -16, -10), 90., .6), ((-16, -7, -17), 200., .55), ((-10, -12, -6), 30., .7), ((-18, -18, -18), 150., .5))
def contact(a):
    """where the fingers stop on a ball of this radius"""
    n, r = a; h = Hand(n, None, ("sphere", r)); h.reset(OPEN_DEG); h.on = True; h.limit[:] = .229
    for k in range(int(1.6 / DT)): h.goal[:] = min(math.radians(OPEN_DEG + 60 * k * DT), math.radians(54)); h.step()
    return float(h.deg().mean())
def quiet(): signal.signal(signal.SIGINT, signal.SIG_IGN); os.nice(15)                       # the servo loop always goes first
class Stopped(Exception): pass
class Twin:
    def __init__(s, a):
        s.cfg = tomllib.load(open(a.config, "rb")); s.head = dict(config=s.cfg, simulated=False); s.L = s.cfg["limits"]; s.n = len(s.cfg["finger"]); s.name = s.cfg["name"]; s.save = a.save; s.rounds = a.rounds
        s.P = [dict(START) for _ in range(s.n)]; s.first = [dict(p) for p in s.P]; s.r = None; s.weight = .10; s.plan = s.L["torque_nm"]; s.rows = []; s.hist = []; s.lock = threading.RLock()
        if a.servo: s.P = load_servo(a.servo, s.n)
        s.H = Hand(s.n, s.P, "ball", contact=True); s.H.ball(None); s.H.reset(0.); s.now = None; s.st = None; s.seen = 0.; s.pred = [0.] * s.n; s.stage = 0; s.round = 0; s.text = "Ready"; s.busy = False; s.quit = False; s.want = threading.Event(); s.runs = 0
        s.pool = ProcessPoolExecutor(max(2, min(4, (os.cpu_count() or 4) - 4)), initializer=quiet); s.angle = sorted(zip(s.pool.map(contact, [(s.n, r) for r in RADII]), RADII)); print("a ball stops the fingers at", ", ".join(f"{2000*r:.0f} mm: {d:.1f}" for d, r in s.angle), flush=True)
    # ---- the prediction: same commands, no peeking at the real angles
    def resync(s, st): s.H.reset(np.array([f["deg"] for f in st["fingers"]])); s.now = st["t"]
    def feed(s, st):
        with s.lock:
            deg = np.array([f["deg"] for f in st["fingers"]]); on = st["mode"] == "ready"; was = s.st; h = s.H; s.st = st; s.seen = time.time()
            if s.now is None or not on or not h.on or not 0 <= st["t"] - s.now < .3: s.resync(st)
            while s.now < st["t"]: h.step(); s.now += DT
            s.pred = h.deg().tolist(); h.on = on; h.goal[:] = np.radians([f["sent"] for f in st["fingers"]]); h.limit[:] = st["torque_nm"] / s.L["stall_nm"]; h.speed[:] = math.radians(s.L["max_speed_deg_s"] * 1.3)
            if on: s.rows.append((st["t"], st["grip"] == "idle", [f["sent"] for f in st["fingers"]], deg, [f["load"] for f in st["fingers"]], s.pred)); del s.rows[:-6000]
            touch = [f["deg"] for f in st["fingers"] if f["touching"]]; g = st["grip"]
            if len(touch) >= 2 and g in ("closing", "holding"):                                      # the real fingers found something: put it in the sim, or resize it
                r = float(np.interp(np.mean(touch), *zip(*s.angle)))
                if s.r is None or abs(r - s.r) > .0015: s.r = r; h.ball(r); s.resync(st); h.on = True; h.goal[:] = np.radians([f["sent"] for f in st["fingers"]])
            if was and was["grip"] != g and g == "missed" and s.r: s.r = None; h.ball(None)
            if was and was["grip"] != g and g == "dropped": s.weight *= 1.6
    def gap(s): return max((abs(a - f["deg"]) for a, f in zip(s.pred, s.st["fingers"])), default=0.) if s.st else 0.
    # ---- the loop
    def cmd(s, **c):
        for r in s.z.get(f"extrahand/{s.name}/cmd", payload=json.dumps(c), timeout=1.):
            if r.ok: return
            raise Stopped(r.err.payload.to_string())
        raise Stopped("The driver did not answer")
    def alive(s):
        if s.quit or not s.busy: raise Stopped("Stopped")
        if time.time() - s.seen > .5: raise Stopped("Lost the driver")
        if s.st["mode"] != "ready": raise Stopped(s.st["fault"] or "Stopped")
    def wait(s, t, until=None):
        e = time.time() + t
        while time.time() < e:
            s.alive()
            if until and until(): return True
            time.sleep(.01)
        return False
    def moves(s, M):
        t0 = s.st["t"]
        for deg, v, t in M:
            s.cmd(do="move", deg=[float(deg[i % 3]) for i in range(s.n)], speed_deg_s=v); s.wait(t)
            if any(f["touching"] for f in s.st["fingers"]): raise Stopped("Something is in the way of the fingers")
        return s.cut(t0, s.st["t"])
    def cut(s, a, b):
        with s.lock: R = [r for r in s.rows if a <= r[0] <= b]
        D = dict(t=np.array([r[0] for r in R]), mode=np.ones(len(R))); [D.update({f"sent{i+1}": np.array([r[2][i] for r in R]), f"deg{i+1}": np.array([r[3][i] for r in R]), f"load{i+1}": np.array([r[4][i] for r in R]), f"pred{i+1}": np.array([r[5][i] for r in R])}) for i in range(s.n)]; return D
    def seen_error(s, *D): return float(np.sqrt(np.mean(np.concatenate([d[f"pred{i+1}"] - d[f"deg{i+1}"] for d in D for i in range(s.n)]) ** 2)))
    def correct(s, A, B):
        """fit on the first moves, keep it only if it also predicts the second ones"""
        cur = [np.array([p[k] for k in KEYS]) for p in s.P]; first = s.round == 1; jobs = [(A, i + 1, s.head, np.clip(c * m, fit.LO * 1.01, fit.HI * .99), 12) for i, c in enumerate(cur) for m in ([1.] * 5, [.7, 1.5, 2., 1.5, 4.])[: 2 if first else 1]]
        R = list(s.pool.map(fit.fit, jobs)); new = [min((r for r in R if r[0] == i + 1), key=lambda r: r[1])[2] for i in range(s.n)]; E = list(s.pool.map(fit.score, [(B, i + 1, p, s.head) for q in (s.P, new) for i, p in enumerate(q)])); old_e, new_e = [e[0] for e in E[:s.n]], [e[0] for e in E[s.n:]]
        take = [b < a * .98 for a, b in zip(old_e, new_e)]
        with s.lock: s.P = [q if t else p for p, q, t in zip(s.P, new, take)]; s.H.set(s.P); s.resync(s.st) if s.st else None
        print(f"  unseen moves: {np.mean(old_e):.2f} -> {np.mean([b if t else a for a, b, t in zip(old_e, new_e, take)]):.2f} deg, kept {sum(take)} of {s.n} corrections", flush=True)
    def rehearse(s):
        """the lowest torque that holds this object in the corrected sim, with margin"""
        if s.r is None: s.plan = s.L["torque_nm"]; return
        ok = list(s.pool.map(tune.holds, *zip(*[(s.n, s.P, tq, ("sphere", s.r), .5, s.weight) for tq in TORQUES]))); good = [tq for i, tq in enumerate(TORQUES) if all(ok[i:])]; s.plan = min(good[0] * MARGIN, s.L["torque_nm"]) if good else s.L["torque_nm"]
    def loop(s):
        s.cmd(do="enable"); e = time.time() + 2
        while s.st["mode"] != "ready":
            if time.time() > e: raise Stopped("The hand did not turn on")
            time.sleep(.01)
        s.cmd(do="open"); s.wait(1.2)
        for s.round in range(1, s.rounds + 1):
            s.stage, s.text = 1, "The hand moves while the sim predicts it blind"; A = s.moves(A_MOVES); s.cmd(do="move", deg=[LOW] * s.n, speed_deg_s=90.); s.wait(.5); B = s.moves(B_MOVES); err = s.seen_error(A, B)
            if not s.st["simulated"]:
                for k in range(5, 0, -1): s.text = f"Put an object between the fingers: gripping in {k}"; s.wait(1.)
            s.text = f"Gripping at {s.plan:.2f} N m"; used = s.plan; s.cmd(do="grip", torque_nm=round(used - 5e-4, 3)); s.wait(4., lambda: s.st["grip"] in ("holding", "missed")); s.wait(1.4); held = s.st["grip"]
            s.stage, s.text = 2, {"holding": f"Feedback: it holds something about {2000*(s.r or 0):.0f} mm wide", "dropped": "Feedback: it slipped, so the sim now assumes more weight", "missed": "Feedback: nothing between the fingers"}.get(held, "Feedback: the grip never settled"); s.wait(1.4); s.cmd(do="open"); s.wait(1.0)
            s.hist.append(dict(err=err, torque=used, grip=held)); print(f"round {s.round}: the sim was {err:.2f} deg off, grip {held} at {used:.3f} N m", flush=True)
            s.stage, s.text = 3, "The sim corrects its servos to match what really happened"; s.correct(A, B); s.wait(.5); s.stage, s.text = 0, "The corrected sim rehearses the next grip"; s.rehearse(); s.wait(.8)
            if s.save: json.dump(dict(fingers=s.P, stall_nm=STALL, object_mm=2000 * s.r if s.r else None, grip_torque_nm=s.plan, rounds=s.hist, simulated_source=s.st["simulated"]), open(s.save, "w"), indent=1)
        s.text = f"Done. The sim went from {s.hist[-s.rounds]['err']:.1f} to {s.hist[-1]['err']:.1f} degrees off"
    def runner(s):
        while not s.quit:
            if not s.want.wait(.2): continue
            s.want.clear(); s.busy = True; s.round = 0; s.text = "Opening the hand"
            try: s.loop()
            except Stopped as e: s.text = str(e)[:1].upper() + str(e)[1:]; print("loop ended:", e, flush=True)
            except Exception as e: s.text = "The twin had an error, see the terminal"; __import__("traceback").print_exc()
            s.stage = 0; s.busy = False; s.runs += 1
            try: s.cmd(do="stop")
            except Exception: pass
    def info(s):
        m = lambda P, k, f=1.: float(np.mean([p[k] for p in P])) * f; L = [["Servo stiffness", m(s.first, "kp"), m(s.P, "kp"), "N m/rad", 1], ["Drag", m(s.first, "damping"), m(s.P, "damping"), "", 2], ["Friction", m(s.first, "friction"), m(s.P, "friction"), "N m", 2], ["Delay", m(s.first, "delay", 1e3), m(s.P, "delay", 1e3), "ms", 0]]
        L += [["Object width", None, 2000 * s.r if s.r else None, "mm", 0], ["Next grip", s.L["torque_nm"], s.plan, "N m", 2]]; f = lambda v, d: "none" if v is None else f"{v:.{d}f}"
        return dict(live=time.time() - s.seen < .5, busy=s.busy, stage=s.stage, round=s.round, rounds=s.rounds, text=s.text, gap=s.gap(), errors=[h["err"] for h in s.hist[-8:]], learned=[dict(name=n, before=f(a, d), now=f(b, d), unit=u if b is not None else "", changed=f(a, d) != f(b, d)) for n, a, b, u, d in L])
if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("--config", default="config/v2.toml"); a.add_argument("--driver", default="tcp/127.0.0.1:7447"); a.add_argument("--at", default="tcp/127.0.0.1:7448"); a.add_argument("--servo", help="start from an earlier correction"); a.add_argument("--save", help="write each correction here"); a.add_argument("--start", action="store_true", help="run the loop once, then exit"); a.add_argument("--rounds", type=int, default=ROUNDS); a.add_argument("--lag", type=float, default=0., help=argparse.SUPPRESS); a.add_argument("--no-view", action="store_true"); A = a.parse_args(); KEYS = fit.KEYS
    import zenoh; c = zenoh.Config(); [c.insert_json5(k, json.dumps(v)) for k, v in (("mode", "peer"), ("scouting/multicast/enabled", False), ("listen/endpoints", [A.at]), ("connect/endpoints", [A.driver]))]
    T = Twin(A); q = queue.SimpleQueue(); T.z = z = zenoh.open(c); view = [0., 0., 1.]; key = f"extrahand/{T.name}/"; [signal.signal(x, lambda *_: setattr(T, "quit", True)) for x in (signal.SIGINT, signal.SIGTERM)]
    def do(m):
        d = json.loads(m.payload.to_string())
        if "view" in d: view[:] = d["view"]
        if d.get("do") == "start" and not T.busy: T.want.set()
        if d.get("do") == "stop": T.busy = False
    s1 = z.declare_subscriber(key + "state", lambda m: q.put(m.payload.to_string())); s2 = z.declare_subscriber(key + "twin/do", do); pic = z.declare_publisher(key + "twin/picture", congestion_control=zenoh.CongestionControl.DROP); inf = z.declare_publisher(key + "twin/info")
    code = 0; k = 0; slow = time.time(); th = threading.Thread(target=T.runner, daemon=True)
    def listen():
        """keeps up with the hand on its own thread, however long a picture takes"""
        global code
        while not T.quit:
            try: T.feed(json.loads(q.get(timeout=.2)))
            except queue.Empty: pass
            except Exception: __import__("traceback").print_exc(); code = 1; T.quit = True
    threading.Thread(target=listen, daemon=True).start()
    try:
        S = None if A.no_view else __import__("twin_scene").Scene(T.n); th.start(); print("twin ready", flush=True); nxt = slow = time.time(); began = False
        while not T.quit:
            if A.start and T.st and not began: T.want.set(); began = True
            if A.start and T.runs: break
            if time.time() < nxt: time.sleep(max(0., min(.01, nxt - time.time()))); continue
            t0 = time.time(); k += 1; inf.put(json.dumps(T.info())); time.sleep(A.lag)
            if S and T.st:
                real = [f["deg"] for f in T.st["fingers"]]; felt = sum(f["touching"] for f in T.st["fingers"]) >= 2; S.view(*view); S.pose(T.pred, real, T.r, T.r if felt else None); im = S.image(); pic.put(struct.pack("<II", im.shape[1], im.shape[0]) + im.tobytes())
            nxt = max(nxt + 1 / 30, t0 + 1.3 * (time.time() - t0))                               # on a slow computer: fewer pictures, never a late loop
    except Exception: import traceback; traceback.print_exc(); code = 1
    T.quit = True; T.busy = False
    if th.is_alive(): th.join(3)
    try: T.cmd(do="stop")
    except Exception: pass
    T.pool.shutdown(wait=False, cancel_futures=True); print(f"twin closed, {k / max(time.time() - slow, 1):.0f} pictures a second", flush=True); s1.undeclare(); s2.undeclare(); z.close(); [c.kill() for c in __import__("multiprocessing").active_children()]; sys.stdout.flush(); os._exit(code)
