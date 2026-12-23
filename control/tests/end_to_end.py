"""Runs the real programs against simulated servos, each case on its own port, all at once. python tests/end_to_end.py"""
import os, sys, subprocess as sp, tempfile, time, json, shutil; from concurrent.futures import ThreadPoolExecutor
C = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); B = os.environ.get("BIN", os.path.join(C, "target", "debug")); T = tempfile.mkdtemp(prefix="hand-test-"); G = json.dumps(dict(do="grip"))
class Rig:
    def __init__(s, k, n=3, obj="ball", cfg=None, sim=(), run=True):
        s.at = f"tcp/127.0.0.1:{17500 + k}"; s.link = f"{T}/s{k}"; s.cfg = cfg or f"{C}/config/sim_v{n-1}.toml"; s.hand = f"v{n-1}"; s.d = None; s.log = f"{T}/{k}.csv"
        s.sim = sp.Popen([sys.executable, f"{C}/sim/servo_sim.py", "--fingers", str(n), "--object", obj, "--link", s.link, *sim], stdin=sp.PIPE, stdout=sp.PIPE, stderr=sp.DEVNULL, text=True); s.sim.stdout.readline()
        if run: s.start()
    def start(s): s.d = sp.Popen([f"{B}/hand-driver", "run", "--config", s.cfg, "--port", s.link, "--at", s.at, "--log", s.log], stdout=sp.PIPE, stderr=sp.STDOUT, text=True); l = s.d.stdout.readline(); assert "ready" in l, l + s.d.stdout.read()
    def say(s, w): s.sim.stdin.write(w + "\n"); s.sim.stdin.flush()
    def task(s, *a, ok=True, inp=None): r = sp.run([f"{B}/hand-task", "--hand", s.hand, "--at", s.at, *a], capture_output=True, text=True, input=inp, timeout=60); assert (r.returncode == 0) == ok, f"{a}: {r.stdout}{r.stderr}"; return r.stdout + r.stderr
    def send(s, ok=True, **c): return s.task("send", json.dumps(c), ok=ok)
    def wait(s, w, t=5):
        e = time.time() + t
        while time.time() < e:
            o = s.task("status")
            if w in o: return o
            time.sleep(.05)
        raise AssertionError(f"never saw '{w}': {o}")
    def end(s):
        if s.d and s.d.poll() is None: s.d.send_signal(2); s.d.wait(5)
        if s.sim.poll() is None:
            try: s.say("quit"); s.sim.wait(5)
            except Exception: s.sim.kill()
def grips(k, n, obj): 
    r = Rig(k, n, obj)
    try: assert "task done" in r.task("run", f"{C}/tasks/grip_auto.toml"); assert "Off" in r.task("status")
    finally: r.end()
    v = [l.split(",") for l in open(r.log).read().splitlines()[2:]]; assert len(v) > 500, len(v); dt = (float(v[-1][0]) - float(v[0][0])) / (len(v) - 1); assert abs(dt - .01) < .0008, f"loop period {dt}"; return f"{1/dt:.0f} Hz"
def missed():
    r = Rig(10, 3, "none")
    try: assert "Missed" in r.task("run", f"{C}/tasks/grip_auto.toml", ok=False); assert "Off" in r.wait("Off")
    finally: r.end()
def dropped():
    r = Rig(11)
    try: r.send(do="enable"); r.send(do="grip"); r.wait("Holding"); time.sleep(.8); r.say("drop"); r.wait("Dropped")
    finally: r.end()
def faults():
    r = Rig(12, 3, "none")
    try:
        for bad, word in (("temp 2 70", "too hot"), ("volts 5", "supply is low"), ("mute 2", "lost contact")):
            r.send(do="enable"); r.say(bad); o = r.wait("Fault"); assert word in o, o; assert "clear the fault" in r.send(ok=False, do="enable"); r.say("ok"); time.sleep(.2); r.send(do="clear_fault"); r.wait("Off")
        r.send(do="enable"); r.send(do="move", deg=[8, -5, -12]); time.sleep(1.6); o = r.wait("Ready"); d = [float(l.split(":")[1].split()[0]) for l in o.splitlines()[1:]]; assert all(abs(a - b) < 1. for a, b in zip(d, (8, -5, -12))), d
        assert "outside" in r.send(ok=False, do="move", deg=[10, 20, 300]); r.task("stop"); r.wait("Off")
    finally: r.end()
def second_driver():
    r = Rig(13)
    try: p = sp.run([f"{B}/hand-driver", "run", "--config", r.cfg, "--port", r.link, "--at", r.at], capture_output=True, text=True, timeout=20); assert p.returncode, p.stdout; r.send(do="enable"); r.d.send_signal(2); assert "motors off" in r.d.stdout.read(); assert "no hand-driver" in r.task("status", ok=False)
    finally: r.end()
def calibration():
    c = f"{T}/cal.toml"; shutil.copy(f"{C}/config/v2.toml", c); r = Rig(14, 3, "ball", c, ("--zero", "12,-30,5", "--sign", "1,-1,1"))
    try:
        assert "not calibrated" in r.send(ok=False, do="enable"); r.d.send_signal(2); r.d.wait(5)
        t = open(c).read(); 
        for z, g in ((12., 1.), (-30., -1.), (5., 1.)): t = t.replace("zero_deg = 0.0\nsign = 1.0\ncalibrated = false", f"zero_deg = {z}\nsign = {g}\ncalibrated = true", 1)
        open(c, "w").write(t); r.start(); r.send(do="enable"); r.send(do="grip"); r.wait("Holding")
    finally: r.end()
def calibrate_command():
    c = f"{T}/cal2.toml"; shutil.copy(f"{C}/config/v2.toml", c); r = Rig(15, 3, "none", c, ("--zero", "12,-30,5", "--sign", "1,-1,1"), run=False)
    try:                                                                       # fingers that do not move must be refused, and nothing saved
        p = sp.run([f"{B}/hand-driver", "calibrate", "--config", c, "--port", r.link], input="\n" * 6, capture_output=True, text=True, timeout=20); assert p.returncode and "Nothing was saved" in p.stderr, p.stderr; assert open(c).read() == open(f"{C}/config/v2.toml").read()
        assert "[1, 2, 3]" in sp.run([f"{B}/hand-driver", "scan", "--port", r.link], capture_output=True, text=True, timeout=30).stdout
        p = sp.run([f"{B}/hand-driver", "set-id", "--port", r.link, "--to", "9"], capture_output=True, text=True, timeout=30); assert p.returncode and "leave only" in p.stderr
        r.say("mute 2"); r.say("mute 3"); time.sleep(.3); p = sp.run([f"{B}/hand-driver", "set-id", "--port", r.link, "--to", "9"], capture_output=True, text=True, timeout=30); assert not p.returncode, p.stderr; assert "[9]" in sp.run([f"{B}/hand-driver", "scan", "--port", r.link], capture_output=True, text=True, timeout=30).stdout
    finally: r.end()
def center():
    r = Rig(16, 3, "none", sim=("--start", "8"), run=False)
    try: p = sp.run([f"{B}/hand-driver", "center", "--port", r.link, "--id", "2"], capture_output=True, text=True, timeout=20); assert not p.returncode and ("at 7 deg" in p.stdout or "at 8 deg" in p.stdout) and "done, at 0" in p.stdout.replace("-0", "0") and "done" in p.stdout, p.stdout + p.stderr
    finally: r.end()
if __name__ == "__main__":
    J = {f"V{n-1} grips the {o}": (grips, i, n, o) for i, (n, o) in enumerate((n, o) for n in (3, 4) for o in ("ball", "cube", "can"))}; J.update({"empty hand reports a miss": (missed,), "drop is noticed": (dropped,), "heat, voltage and lost servo stop it": (faults,), "only one driver, motors off at exit": (second_driver,), "calibrated hand grips": (calibration,), "calibrate, scan and set-id": (calibrate_command,), "center a servo": (center,)}); bad = 0
    with ThreadPoolExecutor(4) as p:
        F = {k: p.submit(*v) for k, v in J.items()}
        for k, f in F.items():
            try: print("pass ", k, f.result() or "", flush=True)
            except Exception as e: bad += 1; print("FAIL ", k, "|", str(e)[:400], flush=True)
    shutil.rmtree(T); print(f"{len(J) - bad} of {len(J)} passed"); sys.exit(bad > 0)
