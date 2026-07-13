# Reproduction Decisions

## D-001 — Baseline isolation

- **Decision:** preserve the original wb-mpc-locoman algorithms and defaults;
  add reproduction code in separate modules and configurations.
- **Reason:** baseline behavior is a required comparison group.
- **Status:** ACCEPTED.

## D-002 — Reproduction robot

- **Decision:** use the full six-axis B2 + Z1 model for Problems 1–3; retain
  the current four-axis model for the original baseline.
- **Reason:** the six-axis configuration has 18 actuated joints, matching the
  paper's model dimension while using repository-native assets.
- **Deviation:** B2 + Z1 is not the paper's ANYmal + Kinova.
- **Status:** ACCEPTED.

## D-003 — Configuration representation

- **Decision:** retain Pinocchio's quaternion free flyer and use manifold
  `integrate/difference` operations.
- **Reason:** changing the repository dynamics stack to MRP would add risk and
  violate the preferred-stack policy.
- **Deviation:** paper Eq. (1) uses three MRP orientation coordinates; this
  implementation has `nq=25`, `nv=24`.
- **Status:** ACCEPTED.

## D-004 — SUF definition

- **Decision:** SUF is implemented only through paper Eqs. (14)–(20), using
  `rho`, `K_lambda`, the base equilibrium equality, and friction/torque robust
  inequalities.
- **Reason:** end-effector force tracking, nominal force margins, and sampled
  directions are different quantities.
- **Status:** ACCEPTED.

## D-005 — Nominal end-effector force

- **Decision:** the nominal Problem 1 end-effector disturbance is zero. The
  nominal `lambda` contains only four point-foot forces.
- **Reason:** paper Eq. (2) states the unexpected end-effector force is zero in
  nominal circumstances.
- **Status:** ACCEPTED.

## D-006 — Reference solver

- **Decision:** use Ipopt as the correctness/reference backend and treat
  Fatrop as a performance backend after numerical acceptance.
- **Reason:** the current Fatrop default probe does not report success, and
  the paper used Knitro, which is not in the repository.
- **Status:** ACCEPTED.

## D-007 — Reproduction criterion

- **Decision:** primary acceptance is equation-level and qualitative-trend
  reproduction on B2 + Z1. Paper absolute force and timing values are
  reference-only.
- **Reason:** original task, trajectory, robot, and controller assets are not
  available.
- **Status:** ACCEPTED AS DEFAULT; may be extended if original assets arrive.

## D-008 — Contact model

- **Decision:** use the paper's four-sided inner friction pyramid and
  nonnegative normal force. Strict `f_n > 0` is represented by the closed
  numerical constraint `f_n >= 0`.
- **Reason:** strict inequalities are not representable in standard NLP
  bounds.
- **Status:** APPROXIMATION, explicitly tested and reported.

## D-009 — Simulation backend

- **Decision:** use MuJoCo 3.10.0 in Phase 6 after explicit dependency
  approval; finite-direction simulation outputs are not called SUF.
- **Status:** PLANNED, dependency not yet added.

## D-010 — Research improvement

- **Decision:** Phase 7 maximizes the minimum `rho` over time using a
  two-stage lexicographic solve, separate from reference Problem 3.
- **Status:** PLANNED.

## D-011 — Phase 0 conda channel lock

- **Decision:** reproduce the observed environment with explicit `conda-forge`
  and `defaults` channels and a channel-qualified `defaults::matplotlib-base`.
- **Reason:** a conda-forge-only exact lock was unsatisfiable on 2026-07-10;
  the existing working environment already contains this mixed-channel build.
- **Compatibility impact:** no package is added or upgraded relative to the
  inspected environment; the previously implicit channel is made explicit.
- **Rollback:** remove `environment.lock.yml` and continue using the original,
  less reproducible `environment.yaml`.
- **Status:** ACCEPTED FOR PHASE 0.

## D-012 — Problem 1 acceleration variable and objective scaling

- **Decision:** introduce `a[k]` as an explicit auxiliary decision variable,
  constrain `v[k+1]=v[k]+h*a[k]`, and enforce RNEA with that same value. Minimize
  `sum h*(w_tau||tau/tau_limit||^2 + w_lambda||lambda/(m*g/4)||^2)`;
  both nonnegative weights are explicit JSON configuration values.
- **Reason:** the auxiliary variable is algebraically equivalent to the paper's
  implicit `(v[k+1]-v[k])/h` in Eqs. (12)–(13) and retains sparse local
  dynamics. Figure 2 permits minimizing actuator torques and contact forces but
  does not prescribe relative physical-unit weights; the stated normalization
  makes the two terms dimensionless. The accepted static/reach configs use
  `w_tau=w_lambda=1`; alternative weights require a distinct config artifact.
- **Deviation:** objective scaling is an implementation choice, not a numerical
  value reported by the paper.
- **Status:** ACCEPTED FOR PHASE 2.

## D-013 — Phase 2 task constraints and solver Hessian

- **Decision:** the one-segment static fixture eliminates foot/hand pose rows
  that are already implied by fixed `q[0]`, `v[0]=v[1]=0`, and Eq. (13). The
  four-second B2+Z1 task explicitly fixes the base pose and prescribes the hand
  pose at every knot; it is labelled **APPROXIMATION** rather than an original
  paper task.
- **Reason:** duplicate pose rows make the one-segment NLP structurally
  overconstrained. Fixing the base makes the declared benchmark genuinely
  quasi-static while remaining an ordinary hard task constraint; it does not
  alter the dynamics, force, friction, bounds, or objective formulation.
- **Solver choice:** use Ipopt limited-memory BFGS. Exact second derivatives of
  Pinocchio's SO(3) logarithm produced a recorded `Invalid_Number_Detected` at
  iteration 96; the paper also reports limited-memory BFGS in Sec. 3.6.
- **Status:** ACCEPTED FOR PHASE 2; the failed exact-Hessian artifact is retained
  under ignored `results/phase_02/quasistatic_4s/`.

## D-014 — Problem 2 scaled response matrices and control-knot convention

- **Decision:** implement the variables called `K_lambda` and `K_tau` in the
  2023 paper as the scaled response matrices introduced with overbars in
  Ferrolho et al. (2020): `K_lambda = rho L_lambda` and
  `K_tau = rho L_tau`, where `L_*` are the unscaled affine gains. Thus, for a
  boundary disturbance `f = rho chi`, `delta_lambda = K_lambda chi` and
  `delta_tau = K_tau chi`, with `||chi||_2 <= 1`. When `rho > 0`, the unscaled
  gains can be recovered by division by `rho`; when `rho = 0`, that division
  is intentionally undefined and is not reported.
- **Reason:** this is the substitution between Eqs. (25) and (26) of the 2020
  derivation and is required to remove bilinear products. It explains the
  otherwise dimensionally ambiguous 2023 Eqs. (16)–(19). Nominal `lambda` and
  `tau` remain fixed Phase 2 data and are never replaced by these adjustment
  matrices.
- **Control-knot convention:** Phase 2 stores `N+1` state knots but only `N`
  inverse-dynamics/contact-force control knots. Problem 2 therefore reports
  `N` SUF values at `trajectory.time[:-1]`, exactly where nominal `tau` and
  `lambda` exist; it does not invent a terminal control or modify the fixed
  trajectory.
- **Numerical transcription:** for fixed nominal Phase 2 data, each cone margin
  `m=b-a^T x` is constant and is rejected before solving if negative. The exact
  second-order-cone inequality `||u||_2 <= m` is then supplied to Ipopt as the
  differentiable equivalent `u^T u <= m^2`. Direction sampling is confined to
  tests and is labelled an approximate oracle, never the formal SUF
  implementation.
- **Status:** ACCEPTED FOR PHASE 3.

## D-015 — Problem 3 objective decomposition and reference weights

- **Decision:** transcribe Problem 3 as the union of the tested Problem 1 and
  Problem 2 variables/constraints. Minimize the dimensionless decomposition
  `J = J_suf + J_tau + J_lambda`, where
  `J_suf=-w_suf sum_k(rho_k/F0)`,
  `J_tau=w_tau sum_k h||tau_k/tau_max||^2`, and
  `J_lambda=w_lambda sum_k h||lambda_k/F0||^2`, with
  `F0=m*g/4`. Save every raw and weighted contribution separately.
- **Reference configuration:** use `w_suf=1`, `w_tau=0`, and `w_lambda=0`.
  Since multiplication by the positive constant `1/F0` does not change the
  optimizer, this is exactly paper Eq. (22), `maximize sum rho`. Nonzero
  regularization remains supported only as an explicit configured deviation;
  it is not used to select or improve the accepted reference result.
- **Comparison metric:** predefine robustness as the sum of independently
  recomputed fixed-trajectory Problem 2 radii on the same eight control knots.
  Report minimum and mean radius as secondary diagnostics. NLP3 is non-worse
  when its independent sum is at least the NLP1 independent sum minus
  `1e-4 N`; no failed knot or run may be removed.
- **Feasibility:** NLP1 and NLP3 use the same task, bounds, contact/friction
  model, and Phase 2 acceptance thresholds. SUF optimization does not relax
  any feasibility gate.
- **API:** pass the already loaded `Problem1Options` separately from
  `Problem3Options`. This makes the reused base-velocity, feasibility, and task
  thresholds explicit and avoids copying them into a second configuration
  type; it refines the earlier abbreviated three-argument planned contract.
- **Status:** ACCEPTED FOR PHASE 4.

## D-016 — Phase 0 initialization erratum and artifact invalidation

- **Decision:** withdraw the claim that the existing Phase 0 solver artifacts
  reproduce `main.py`. Mark them `INVALID_HARNESS` for comparisons and reopen
  the baseline-solver portion of Phase 0.
- **Evidence:** the smoke builder omitted `main.py`'s pre-OCP
  `pin.computeAllTerms`; `OCP.__init__` therefore captured `mass=-1.0` instead
  of `77.26826983000421 kg`. With the true initialization order, original
  moving Fatrop and Ipopt options succeed in 5 and 16 iterations with aggregate
  violations `5.126e-10` and `1.213e-10`.
- **Downstream decision:** retain Phase 1--4 acceptance. Their isolated
  `RoLoMaModel` calls `pin.computeTotalMass`, they do not load Phase 0
  trajectories, and all force/SUF scaling uses that positive mass.
- **Minimum repair:** correct only the experiment builder first, add
  mass/gravity-target regressions, recreate the clean environment and
  regenerate artifacts. Do not increase solver iterations to conceal the
  initialization error.
- **Shared-code alternative:** replacing `data.mass[0]` in the baseline OCP
  constructor requires separate approval and regression of every OCP variant.
- **Remediation result:** corrected clean-prefix Fatrop/Ipopt/static solves and
  a 200-loop Fatrop optimizer sequence pass; historical artifacts are isolated
  under `results/phase_00/invalid_harness/`.
- **Status:** ACCEPTED ERRATUM; MINIMUM REPAIR COMPLETE.
