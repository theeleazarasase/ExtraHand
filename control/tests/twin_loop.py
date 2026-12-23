"""The live twin against a stand-in hand whose servo numbers it is never told. python tests/twin_loop.py     (about a minute)"""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); from end_to_end import *
def twin(r, k, *a): return sp.Popen([sys.executable, f"{C}/sim/twin.py", "--config", r.cfg, "--driver", r.at, "--at", f"tcp/127.0.0.1:{17600 + k}", "--no-view", "--start", *a], stdout=sp.PIPE, stderr=sp.DEVNULL, text=True)
def until(p, w):
    for l in p.stdout:
        if w in l: return l
    raise AssertionError(f"the twin never said '{w}'")
def corrects(k, n, obj, mm):
    r = Rig(k, n, obj, sim=("--servo", f"{C}/sim/standin_v{n-1}.json")); out = f"{T}/t{k}.json"
    try:
        p = twin(r, k, "--rounds", "2", "--save", out); p.communicate(timeout=75); j = json.load(open(out)); e = [h["err"] for h in j["rounds"]]; assert len(e) == 2 and e[0] > 1 and e[1] < .15 * e[0], e
        assert all(h["grip"] == "holding" for h in j["rounds"]), j["rounds"]; assert abs(j["object_mm"] - mm) < 6, j["object_mm"]; assert j["rounds"][1]["torque"] < .43, j["rounds"]; assert "Off" in r.task("status"); return f"{e[0]:.2f} -> {e[1]:.2f} deg, object {j['object_mm']:.0f} mm, grip {j['rounds'][0]['torque']:.2f} -> {j['rounds'][1]['torque']:.2f} N m"
    finally: p.kill(); r.end()
def stopped():
    r = Rig(24)
    try: p = twin(r, 24); until(p, "twin ready"); r.wait("Ready"); time.sleep(1.5); r.task("stop"); time.sleep(1.5); assert "Off" in r.task("status"); assert "Stopped" in until(p, "loop ended"); p.wait(8)
    finally: p.kill(); r.end()
def dropped_loop():
    r = Rig(25); out = f"{T}/t25.json"
    try: p = twin(r, 25, "--rounds", "1", "--save", out); until(p, "twin ready"); r.wait("Holding", 20); time.sleep(.75); r.say("drop"); p.communicate(timeout=30); assert json.load(open(out))["rounds"][0]["grip"] == "dropped"
    finally: p.kill(); r.end()
def slow_pictures():
    r = Rig(27); out = f"{T}/t27.json"
    try: p = twin(r, 27, "--rounds", "1", "--lag", "0.4", "--save", out); p.communicate(timeout=60); j = json.load(open(out)); assert j["rounds"][0]["grip"] == "holding", j["rounds"]
    finally: p.kill(); r.end()
def killed():
    r = Rig(26)
    try: p = twin(r, 26); until(p, "twin ready"); r.wait("Ready"); time.sleep(1); p.send_signal(2); p.wait(10); r.wait("Off", 2)
    finally: p.kill(); r.end()
if __name__ == "__main__":
    J = {"V2 corrects itself, finds the ball": (corrects, 20, 3, "ball", 54), "V3 corrects itself, finds the ball": (corrects, 21, 4, "ball", 54), "Stop ends the loop": (stopped,), "a drop is noticed": (dropped_loop,), "slow pictures do not hold up the loop": (slow_pictures,), "closing the twin turns the motors off": (killed,)}; bad = 0
    with ThreadPoolExecutor(2) as p:                         # two at a time, so they do not starve each other's 100 Hz loop
        for k, f in {k: p.submit(*v) for k, v in J.items()}.items():
            try: print("pass ", k, f.result() or "", flush=True)
            except Exception as e: bad += 1; print("FAIL ", k, "|", repr(e)[:400], flush=True)
    shutil.rmtree(T); print(f"{len(J) - bad} of {len(J)} passed"); sys.exit(bad > 0)
