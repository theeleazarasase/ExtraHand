"""Real to sim: find the servo numbers that make the MuJoCo fingers move like the logged ones.
  python sim/fit.py logs/measure.csv --check logs/other_run.csv --out sim/servo_v2.json
Logs come from hand-driver --log. Use an empty hand (hand-task measure). Each finger is fitted on its own.
Motion alone cannot give absolute torque: STALL stays the seller's figure until a fingertip is pressed on a scale."""
import argparse, sys; from servo_model import *; from multiprocessing import Pool; from scipy.optimize import least_squares
KEYS = ("kp", "damping", "friction", "armature", "delay"); LO = np.array([4., .05, .002, .002, .001]); HI = np.array([80., 2., .4, .15, .06])
def read(path):
    with open(path) as f: head = json.loads(f.readline()[2:]); D = np.genfromtxt(f, delimiter=",", names=True)
    return head, D
def replay(D, i, P, head):
    """finger i, driven by the logged commands -> angle and load at the logged times"""
    L = head["config"]["limits"]; h = Hand(3, P, None, contact=False); h.reset(D[f"deg{i}"][0]); h.speed[:] = math.radians(L["max_speed_deg_s"] * 1.3); h.limit[:] = L["torque_nm"] / L["stall_nm"]
    t = D["t"]; on = D["mode"] == 1; sent = np.radians(D[f"sent{i}"]); out = np.zeros((len(t), 2)); now = t[0]
    for k in range(len(t)):
        while now < t[k]: h.step(); now += DT
        out[k] = h.deg()[0], h.duty[0]; h.on = bool(on[k]); h.goal[:] = sent[k]                       # the driver reads first, then sends
    return out, on
def error(D, i, P, head): o, on = replay(D, i, P, head); return np.stack([o[on, 0] - D[f"deg{i}"][on], o[on, 1] - D[f"load{i}"][on]])
def fit(a):
    D, i, head, x0, *n = a; to = lambda z: dict(zip(KEYS, map(float, np.exp(z)))); f = lambda z: (error(D, i, to(z), head) / np.array([[.3], [.05]])).ravel()
    r = least_squares(f, np.log(x0), bounds=(np.log(LO), np.log(HI)), diff_step=.04, max_nfev=n[0] if n else 14, loss="soft_l1"); return i, r.cost, to(r.x)
rms = lambda e: (float(np.sqrt(np.mean(e[0] ** 2))), float(np.abs(e[0]).max()))
def score(a): return rms(error(*a))
if __name__ == "__main__":
    a = argparse.ArgumentParser(); a.add_argument("log"); a.add_argument("--check"); a.add_argument("--out", default=os.path.join(HERE, "servo_fit.json")); A = a.parse_args()
    head, D = read(A.log); n = len(head["config"]["finger"])
    for q in filter(None, (A.log, A.check)):
        E = read(q)[1]; on = np.atleast_1d(E["mode"]) == 1
        if on.sum() < 200: sys.exit(f"{q}: the motors were hardly on, so there is nothing to fit. Record hand-task measure.")
        if (np.atleast_1d(E["grip"])[on] != 0).any(): sys.exit(f"{q}: this log has gripping in it. Fitting needs free motion with an empty hand: record hand-task measure.")
    x = np.array([START[k] for k in KEYS]); starts = (x, x * [2., 1.5, 2., .5, 4.])
    with Pool(6) as p:
        R = p.map(fit, [(D, i, head, s) for i in range(1, n + 1) for s in starts], chunksize=1); P = [min((r for r in R if r[0] == i), key=lambda r: r[1])[2] for i in range(1, n + 1)]
        for i, q in enumerate(P): print(f"finger {i+1}: " + ", ".join(f"{k} {v:.4g}" for k, v in q.items())); [print(f"  warning: {k} hit the edge of its allowed range") for k, l, h in zip(KEYS, LO, HI) if q[k] < l * 1.02 or q[k] > h * .98]
        rep = {}
        for name, path in (("fitted log", A.log), ("check log", A.check)):
            if not path: continue
            hd, E = read(path); s = p.map(score, [(E, i, q, hd) for i in range(1, n + 1) for q in (START, P[i - 1])], chunksize=1); b, c = np.array(s[::2]), np.array(s[1::2]); rep[name] = dict(before_rms_deg=b[:, 0].round(3).tolist(), after_rms_deg=c[:, 0].round(3).tolist())
            print(f"{name}: average error {b[:,0].mean():.2f} -> {c[:,0].mean():.2f} deg, worst {b[:,1].max():.1f} -> {c[:,1].max():.1f} deg")
    json.dump(dict(fingers=P, stall_nm=STALL, from_log=os.path.basename(A.log), simulated_source=head["simulated"], report=rep), open(A.out, "w"), indent=1); print("saved", A.out)
