"""
Rank test for continuous rotation about the palm normal (docs/PROOFS.md, Proof 2).

For each configuration the hand grasps a 54 mm sphere palm-down in the MuJoCo twin. At the
settled grasp, for every holding pair (i, j) with relocating finger k:

  G_ij = [t_iᵀ J_i ; t_jᵀ J_j ; n_iᵀ J_i ; n_jᵀ J_j] · S        (4 x n_motors)

  J_i  point Jacobian (hand dofs) of finger i at its contact with the object
  n_i  contact normal (object centre -> contact), t_i = n̂ × r_i / |n̂ × r_i| with n̂ the palm
       normal and r_i the contact position relative to the object centre, ρ_i = |n̂ × r_i|
  S    actuation coupling matrix (extrahand.actuation_matrix): one column per motor; the
       compliant flexion mode is not a column (passive motion cannot drive steady rotation)

(P) power stroke — PROOFS.md's condition: ∃u  G_ij u = [ρ_i, ρ_j, 0, 0]  (ω = 1, no normal
    motion that breaks the grasp). Checked as relative least-squares residual < TOL.
(R) relocation — the "third finger releases" clause, made explicit. With both holding contacts
    still (u ∈ null(G_ij)), finger k must be able to lift off AND move sideways independently,
    or it can only retrace one curve and never re-grasp at a new angle:
      rank [t_kᵀ J_k ; n_kᵀ J_k] S N = 2,   N = null(G_ij).
    Checked as σ_2 of that matrix over ||J_k S|| (largest tip speed of finger k) > R_TOL = 1e-3
    (a rank test: failing designs give exactly 0); the value itself is reported as a conditioning margin.
    (An instantaneous "t_kᵀJ_k S N ≠ 0" test is too weak: at a swivelled pose a tendon alone
    moves the tip partly sideways, along a single curve.)

Continuous rotation possible  <=>  P and R hold for all three pairs (every gait phase), at every
tested grasp. Bounded rotation about the palm normal  <=>  P holds for some pair.

Extended candidates (extrahand.py) need two generalisations of S, both stated in the table:
  A4c  S is phase-dependent: in the phase where k relocates, the ring column moves only the
       engaged holders i, j; finger k's clutch is open and its unloaded swivel is moved by its
       return spring (counted as an available direction: the finger carries no load).
  H3   the tendon column is contact-constrained (Birglen-style): for a finger touching the
       object, the joint motion under extra tension solves  K dq = R^T δT - A^T λ,  A dq = 0
       (A = n^T J, no motion into the contact), so a blocked finger's tension goes into its swivel.
  C1   one column: the three H3 columns driven together by the camshaft.

  python extrahand_rank.py     -> results_extrahand_rank.json, results_extrahand_rank.md
"""
import json, itertools, numpy as np, mujoco
from extrahand import CONFIGS, FINGERS, IDX, R_RATIO, C_H, actuation_matrix, settle_grasp, stiffness, kind_of

TOL = 0.05
R_TOL = 1e-3
NHAND = 9                      # hand dofs come first in qvel: f{0,1,2}_{sw,prox,dist}
PALM_N = np.array([0, 0, -1.0])  # palm normal in world (palm faces down)


def grasp(cfg, flex=0.7, swivel=0.0, offset=(0, 0)):
    """Close on the sphere with it held in place, then release under gravity and settle."""
    m, d, _ = settle_grasp(cfg, flex, swivel, offset)
    return m, d


def phase_S(cfg, m, con, i, j, k):
    """Actuation matrix for the gait phase where i, j hold and k relocates."""
    kind = kind_of(cfg)
    if kind == "clutch":
        S, _ = actuation_matrix(m, cfg)                  # 3 tendon columns
        ring = np.zeros(9); ring[[IDX[f"{i}_sw"], IDX[f"{j}_sw"]]] = 1 / np.sqrt(2)
        ret = np.zeros(9); ret[IDX[f"{k}_sw"]] = 1       # passive return of the unloaded swivel
        return np.column_stack([S, ring, ret])
    if kind in ("helix", "cam"):
        K = stiffness(cfg); cols = []
        for f in FINGERS:
            jj = [IDX[f"{f}_sw"], IDX[f"{f}_prox"], IDX[f"{f}_dist"]]
            Kf = K[np.ix_(jj, jj)]; r = np.array([-C_H, 1.0, R_RATIO])
            if f in con:
                A = (con[f]["n"] @ con[f]["J"])[jj][None, :]
                KKT = np.block([[Kf, A.T], [A, np.zeros((1, 1))]])
                dq = np.linalg.solve(KKT, np.r_[r, 0])[:3]
            else:
                dq = np.linalg.solve(Kf, r)
            c = np.zeros(9); c[jj] = dq; cols.append(c / np.linalg.norm(c))
        S = np.column_stack(cols)
        return S.sum(1, keepdims=True) if kind == "cam" else S
    return actuation_matrix(m, cfg)[0]


def contacts(m, d):
    """Force-weighted contact point and normal per finger, against the object."""
    obj = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")
    c = d.xpos[obj].copy(); acc = {}
    for i in range(d.ncon):
        con = d.contact[i]; b1, b2 = m.geom_bodyid[con.geom1], m.geom_bodyid[con.geom2]
        if obj not in (b1, b2): continue
        body = b2 if b1 == obj else b1
        f = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, body).split("_")[0]
        if f not in FINGERS: continue
        fv = np.zeros(6); mujoco.mj_contactForce(m, d, i, fv); w = max(fv[0], 1e-6)
        a = acc.setdefault(f, [np.zeros(3), 0.0, body]); a[0] += w * con.pos; a[1] += w
    out = {}
    for f, (p, w, body) in acc.items():
        p = p / w; r = p - c; n = r / np.linalg.norm(r)
        tv = np.cross(PALM_N, r); rho = np.linalg.norm(tv)
        jp = np.zeros((3, m.nv)); mujoco.mj_jac(m, d, jp, None, p, body)
        out[f] = dict(J=jp[:, :NHAND], n=n, t=tv / rho, rho=rho, force=w)
    return out


def test_grasp(cfg, m, d):
    con = contacts(m, d); rows = []
    for i, j in itertools.combinations(FINGERS, 2):
        k = next(f for f in FINGERS if f not in (i, j))
        if i not in con or j not in con:
            rows.append(dict(pair=f"{i}{j}", held=False)); continue
        ci, cj = con[i], con[j]
        S = phase_S(cfg, m, con, i, j, k)
        G = np.vstack([ci["t"] @ ci["J"], cj["t"] @ cj["J"], ci["n"] @ ci["J"], cj["n"] @ cj["J"]]) @ S
        b = np.array([ci["rho"], cj["rho"], 0, 0])
        u, *_ = np.linalg.lstsq(G, b, rcond=None)
        p_res = np.linalg.norm(G @ u - b) / np.linalg.norm(b)
        sv = np.linalg.svd(G, compute_uv=False)
        # relocation: with both holding contacts still (u in null(G_ij)), finger k must be able to
        # lift off (normal) AND move sideways (tangential) independently -> rank 2 of [t_k; n_k] J_k S N
        if k in con:
            Jk, tk, nk = con[k]["J"], con[k]["t"], con[k]["n"]
        else:  # finger k not touching: use its tip site
            sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{k}_tip")
            jp = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jp, None, sid); Jk = jp[:, :NHAND]
            r = d.site_xpos[sid] - d.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "obj")]
            nk = r / np.linalg.norm(r); tk = np.cross(PALM_N, r); tk /= np.linalg.norm(tk)
        _, s, Vt = np.linalg.svd(G)
        rank = int((s > 1e-9 * max(s.max(), 1e-12)).sum()) if s.size else 0
        N = Vt[rank:].T
        free = np.linalg.norm(Jk @ S, 2)   # finger k's largest tip speed per unit motor command
        Mk = np.vstack([tk @ Jk, nk @ Jk]) @ S @ N if N.size else np.zeros((2, 0))
        sk = np.linalg.svd(Mk, compute_uv=False) if Mk.size else np.zeros(2)
        r_gain = float(sk[1] / free) if (len(sk) > 1 and free > 1e-12) else 0.0
        rows.append(dict(pair=f"{i}{j}", held=True, P_residual=float(p_res), P=bool(p_res < TOL),
                         G_sv=[float(x) for x in sv], R_gain=float(r_gain), R=bool(r_gain > R_TOL),
                         rank_tangential=int(np.linalg.matrix_rank(G[:2], tol=TOL * np.abs(G).max() + 1e-12))))
    return rows


GRASPS = [dict(flex=f, offset=o, swivel=s)
          for f in (0.5, 0.8)
          for o in ((0, 0), (0.002, -0.001))
          for s in (0.0, 0.25)]


def run():
    res = {}
    for cfg, c in CONFIGS.items():
        per = []
        for g in GRASPS:
            if c["swivel"] not in ("independent", "ring") and g["swivel"] != 0: continue
            sw = g["swivel"] if c["swivel"] == "ring" else [g["swivel"], -g["swivel"], 0.5 * g["swivel"]]
            m, d = grasp(cfg, g["flex"], sw, g["offset"])
            per.append(dict(grasp=g, pairs=test_grasp(cfg, m, d)))
        held = [p for gr in per for p in gr["pairs"] if p["held"]]
        P_all = all(p["P"] for p in held) and len(held) > 0
        R_all = all(p["R"] for p in held) and len(held) > 0
        res[cfg] = dict(motors=c["motors"], swivel=c["swivel"], spools=len(c["tendons"]),
                        n_pairs_tested=len(held),
                        P_worst_residual=max(p["P_residual"] for p in held),
                        P_best_residual=min(p["P_residual"] for p in held),
                        R_min_gain=min(p["R_gain"] for p in held),
                        P_any=any(p["P"] for p in held), P_all=P_all, R_all=R_all,
                        continuous="yes" if (P_all and R_all) else ("symmetric grasps only" if (R_all and any(p["P"] for p in held)) else "no"),
                        bounded=any(p["P"] for p in held),
                        grasps=per)
        r = res[cfg]
        print(f"{cfg}: pairs={r['n_pairs_tested']:2d}  P worst residual {r['P_worst_residual']:.3f}  "
              f"R min gain {r['R_min_gain']:.3f}  -> continuous {r['continuous']}")
    return res


DRIVE = {"tendon": None, "direct": ("9 position servos", "independent"),
         "differential": ("2 tendons / finger, sum", "difference of the 2 tendons"),
         "clutch": ("3 spools", "continuous ring + tension clutches"),
         "helix": ("3 spools", "contact-triggered (tendon, preloaded spring)"),
         "cam": ("1 camshaft -> 3 tendons", "contact-triggered"),
         "linkage": ("3 servos, four-bar linkage fingers", "locked")}
NOTE = {"clutch": " (phase-dependent S)", "helix": " (contact-constrained S)", "cam": " (contact-constrained S)"}


def table(res):
    L = ["| Config | Motors | Flexion | Swivel | (P) power stroke residual, best / worst | (R) relocation: σ₂ margin, min | Bounded z-rotation | **Continuous rotation possible** |",
         "|---|---|---|---|---|---|---|---|"]
    for cfg, r in res.items():
        kind = kind_of(cfg)
        fl, sw = DRIVE[kind] or ("3 spools" if r["spools"] == 3 else "1 spool + whiffletree", r["swivel"])
        L.append(f"| {cfg}{NOTE.get(kind, '')} | {r['motors']} | {fl} | {sw} | "
                 f"{r['P_best_residual']:.3f} / {r['P_worst_residual']:.3f} ({'pass' if r['P_all'] else ('symmetric grasps only' if r['P_any'] else 'fail')}) | {r['R_min_gain']:.3f} ({'pass' if r['R_all'] else 'fail'}) | "
                 f"{'yes' if r['bounded'] else 'no'} | **{r['continuous']}** |")
    L.append(f"\n(P) passes at residual < {TOL}; (R) is a rank test (σ₂ > {R_TOL}; failing designs give exactly 0) and σ₂ is the conditioning margin. Each config tested at up to {len(GRASPS)} palm-down grasps of a 54 mm, 75 g sphere "
             "(flexion 0.5/0.8, centred/offset object, swivel 0/0.25 rad where a servo or ring sets it) x 3 holding pairs. "
             "Sticking contacts assumed: a gait that relocates a finger by sliding is outside the test.")
    return "\n".join(L)


if __name__ == "__main__":
    res = run()
    json.dump(res, open("results_extrahand_rank.json", "w"), indent=1)
    md = table(res); open("results_extrahand_rank.md", "w").write(md + "\n"); print(md)
