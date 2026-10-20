# Proofs for the platform paper

These are the stability and feasibility arguments behind the arm controller (`arm_6dof/control/controller.py`) and the hand study
([CORL_PLATFORM_PLAN.md](CORL_PLATFORM_PLAN.md) §4).

**Ogata, *Modern Control Engineering*, 5th ed. (2010).** Section and page numbers are the book's own printed numbers.
- **§10–8 and Problem A–10–15 (pp. 794–795, 845–846):** the Lyapunov matrix equation AᵀP + PA = −Q.
- **§9–6:** the controllability rank test.
- **§2–7:** linearization.
- **§8–6:** two-degree-of-freedom control.
- **§7–9:** experimental transfer functions.

Ogata does not treat nonlinear Lyapunov stability directly; for that it cites Hahn (1963) and LaSalle & Lefschetz (1961) [refs H–1, L–1]. Proof 1 uses that nonlinear method, the standard one for manipulators (Takegaki & Arimoto 1981).

---

## Proof 1: the arm's PD + gravity-compensation controller is stable (with the J2 spring balancer)

**Model.** For the arm's joint angles q ∈ ℝ⁶,

  M(q) q̈ + C(q, q̇) q̇ + g(q) + τ_f(q̇) = τ,

where:
- M(q) is the mass matrix, symmetric positive definite, *including the reflected rotor inertia (armature)*.
- g(q) = ∂U/∂q with **U = U_gravity + U_spring**. The J2 balancer is a zero-length spring, which is conservative, so it simply adds to the potential. (The MuJoCo model represents it as the tendon spring `J2_balancer`.)
- τ_f is joint friction (the printed cycloid). We assume it is **dissipative**: q̇ᵀτ_f(q̇) ≥ 0. This holds for viscous friction and for Coulomb friction, including friction-loss models like MuJoCo's `frictionloss`.

**Controller** (what `ArmController` computes when feedforward is off, i.e. regulation to a fixed target q_d):

  τ = K_p (q_d − q) − K_d q̇ + ĝ(q),   with K_p, K_d ≻ 0 diagonal

(`ArmController` itself uses K_d (q̇_d − q̇); for a fixed target q̇_d = 0, so the two are the same.)

`g_hat` returns qfrc_bias − qfrc_passive. At zero velocity this is exactly g(q) minus the balancer spring's force, so ĝ = g when the model is exact.

**Claim.** If ĝ = g:
- **(a)** with no Coulomb friction, q_d is globally asymptotically stable;
- **(b)** with Coulomb friction of magnitude F_c, every trajectory converges to the set {q̇ = 0, |K_p(q_d − q)|ᵢ ≤ F_c,i}. That set is the **deadband**.

**Proof.** Let e = q − q_d and use the energy-like Lyapunov candidate

  V(e, q̇) = ½ q̇ᵀ M(q) q̇ + ½ eᵀ K_p e.

V is positive definite and radially unbounded, because M ≻ 0 and K_p ≻ 0. (Ogata §10–8 uses the same idea for the linear case: a quadratic form xᵀPx with P ≻ 0.)

Differentiate along trajectories and substitute the dynamics and the controller:

  V̇ = q̇ᵀM q̈ + ½ q̇ᵀṀ q̇ + q̇ᵀK_p e
    = q̇ᵀ(τ − C q̇ − g − τ_f) + ½ q̇ᵀṀ q̇ + q̇ᵀK_p e
    = q̇ᵀ(−K_p e − K_d q̇ + ĝ − g) − q̇ᵀτ_f + ½ q̇ᵀ(Ṁ − 2C) q̇ + q̇ᵀK_p e.

With the Christoffel choice of C, the matrix Ṁ − 2C is skew-symmetric, so its quadratic form is zero. With ĝ = g, the K_p e terms cancel and

  **V̇ = −q̇ᵀK_d q̇ − q̇ᵀτ_f(q̇) ≤ −q̇ᵀK_d q̇ ≤ 0.**

So V never increases, and the trajectories stay bounded.

Next apply LaSalle's invariance principle [L–1]: trajectories converge to the largest invariant set in {V̇ = 0} = {q̇ = 0}. On that set q̈ = 0, so the dynamics reduce to K_p e = −τ_f,static.
- **(a)** With no Coulomb friction, τ_f(0) = 0, so e = 0: global asymptotic stability.
- **(b)** With Coulomb friction, the static friction can absorb any |K_p e|ᵢ ≤ F_c,i, so the arm stops in the deadband. ∎

**What this explains in our results.** The simulation's plain-PD and PD + gravity rows (`evaluate.py`) stop 38–100 mm from the target, but they don't oscillate. The proof predicts exactly that: they stop inside the friction deadband. The friction compensator in `ArmController` (the tanh term, applied by direction) shrinks F_c to an effective (1 − α)F_c, and that is why the full controller holds within 0.10 mm.

**When the model is wrong (ĝ ≠ g).** Let Δg = ĝ − g. The equilibrium moves to the solution of K_p e = Δg(q_d + e). If K_p > sup ‖∂Δg/∂q‖, that solution is unique and stable, and ‖e‖ ≤ ‖K_p⁻¹‖ · sup‖Δg‖ (Tomei 1991). For the budget arm, an unknown 0.5 kg payload gives Δg ≈ 3.3 N·m at J2. The bound ‖e‖ ≤ Δg/K_p,J2 with K_p,J2 = M_jj ω_n² gives the "payload est. 0 kg" row: 21 mm at the tool.

**Not covered (state these in the paper):**
- torque saturation at the peak limits
- the 1 kHz discrete implementation (but ω_n = 12 rad/s is about 500 times slower than the sample rate, so the continuous-time argument is a good approximation; compare Ogata §7–9 / Ch. 8)
- the printed reducers' backlash
- DAC quantization: 0.04 N·m per code on J2, which adds a further deadband of that size

## Proof 2: the necessary condition for continuous rotation (hand)

**Setup.** The hand's joint velocities are q̇ = S u̇ + q̇_c, where:
- S is the **actuation coupling matrix** for a cartridge. Each column is a motor, and the entries come from tendon moment arms and gear ratios.
- q̇_c is motion through the compliant (spring) directions, driven only by contact forces.

The fingertip velocities are v = J(q) q̇.

**Condition (necessary).** Take any phase of a gait in which fingers i and j hold the object while finger k relocates. For the object to turn about the palm normal n while the grasp is kept, the holding fingertips must move in the tangential directions t_i = n × r_i. Their motion must be *commanded* by the motors, not left to passive compliance, because passive motion only relaxes the grasp; it cannot drive steady rotation. So:

  ∃ u̇ :  [t_iᵀ J_i; t_jᵀ J_j] S u̇ = [ω r_i; ω r_j] with ω ≠ 0, and no normal-direction motion that breaks the grasp.

This is a **rank / range condition** on the reduced matrix G_ij = [t_iᵀ J_i; t_jᵀ J_j; n_iᵀ J_i; n_jᵀ J_j] S. It has the same structure as Ogata's controllability rank test (§9–6): a configuration that fails it cannot reach the rotating state, whatever the controller does.

**Predictions to test with RL** (computed in the extraHand twin session):

| Config | Why | Predicted rotation |
|---|---|---|
| **A3, A1** | swivel locked, so t_iᵀJ_i S = 0 | bounded only |
| **A4** | coupled symmetric swivel: the tangential motions of the three fingers are tied together, so the holding pair cannot turn the object while the third finger releases | bounded only (*to be confirmed numerically*) |
| **A6** | independent swivels | the condition holds |

The paper's evidence then has two parts: the analytic table, and RL policies that never exceed the bound in the configurations that fail it.

## Proof 3: underactuated finger statics (design rule for spring rates)

This is a placeholder for the grasp-stability analysis of the two-joint tendon finger (Birglen, Laliberté & Gosselin, *Underactuated Robotic Hands*, 2008).
- **What it gives:** the contact forces f = J⁻ᵀ(T r − K_s θ), from the tendon tension T, the moment arms r and the spring stiffness K_s.
- **What it decides:** the spring stiffnesses for which the finger does not **eject** the object, i.e. both phalanx forces stay ≥ 0 over the range of grasp.
- **Where it comes from:** this is the same mechanism our Model O twin already models.
