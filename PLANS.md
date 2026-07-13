# RoLoMa Reproduction Execution Plan

Execution update (2026-07-13): the clean-install portion of Phase 0 is
**VERIFIED**, but its baseline-solver evidence is **REOPENED** because the smoke
builder omitted `main.py`'s required Pinocchio data initialization. Phases
1--3 remain **VERIFIED** because their independent adapter computes total mass
directly and consumes no Phase 0 artifact. Phase 4 is **PARTIALLY VERIFIED**:
the joint Problem 3 implementation passes feasibility, independent-SUF,
non-worsening, and deterministic gates, but the predefined standing-reach task
improved independent `sum rho` by only numerical roundoff rather than 1%. See
`docs/reproduction/reports/phase_04.md` and
`docs/reproduction/reports/baseline_initialization_erratum.md`. The repository
assessment below records the state at plan approval; its initial baseline
solver conclusions have been superseded by that erratum.

## 1. Objective and sources of truth

Preserve the wb-mpc-locoman baseline and reproduce Ferrolho et al. (2023)
NLP Problems 1, 2, and 3 on the repository-native B2 + six-axis Z1 model.
Acceptance prioritizes the paper equations and qualitative robustness trends;
absolute ANYmal+Kinova force values and solve times remain **NOT VERIFIED**.

Source precedence is: paper mathematics, `DECISIONS.md`, tested repository
behavior, then source comments. Every discrepancy is recorded rather than
silently resolved.

## 2. Current repository assessment

- `main.py` is a hard-coded, online tracking MPC entrypoint.
- Five dynamics/OCP variants exist: centroidal velocity/acceleration,
  whole-body acceleration, ABA, and RNEA.
- The full Z1 model supports `nq=25`, `nv=24`, `nj=18`; the baseline default
  locks two arm joints and uses `nq=23`, `nv=22`, `nj=16`.
- Existing contact constraints use a quadratic cone, swing zero force and
  stance zero velocity. They do not implement the paper's fixed stance
  locations and four-sided inner friction pyramid.
- Existing RNEA torque limits cover only `tau_nodes` (default 3).
- No test suite, experiment configuration, result manifest, Problem 2, SUF,
  or Problem 3 implementation exists.
- Clean conda resolution is **PARTIALLY VERIFIED**; actual clean installation
  and baseline convergence are **NOT VERIFIED**.

## 3. Locked architecture and data contracts

- Problems 1–3 use the full six-axis arm; the original baseline remains
  four-axis and unchanged.
- Quaternion configurations use Pinocchio manifold operations and are a
  documented deviation from the paper's MRP representation.
- Nominal `lambda` is `[N,4,3]` point-foot force only. End-effector force is
  the unknown disturbance and is zero in nominal Problem 1.
- Public APIs:

```python
solve_problem1(model, task, options) -> TrajectoryResult
analyze_suf(model, trajectory, task, options) -> SufResult
solve_problem3(model, task, problem1_options, problem3_options)
    -> RobustTrajectoryResult
validate_result(model, task, result) -> ResidualReport
```

- `TrajectoryResult` stores `time,q,v,a,tau,lambda,contact_active,foot_targets`.
- `SufResult` stores `rho,K_lambda,K_tau`, active constraints, solver metadata,
  and classified residuals.
- Arrays are NPZ; configurations, residuals, and manifests are JSON. Plots are
  generated only from saved arrays.

## 4. Global acceptance and reporting

Every phase has one coherent commit and a `docs/reproduction/reports/phase_XX.md`.
A report records the hypothesis, equations, changed/added/removed files,
commands, tests, solver/version/status, objective, iterations, wall time,
classified residuals, seed, config, manifest, commit, diff review, limitations,
rollback, and the next entry condition.

No phase advances unless its gate passes or it is explicitly marked `BLOCKED`
and the project lead approves continuing. Status vocabulary is `VERIFIED`,
`PARTIALLY VERIFIED`, `NOT VERIFIED`, `BLOCKED`, and `APPROXIMATION`.

## 5. Phases

### Phase 0 — Environment and original baseline

**Execution erratum (2026-07-13): REOPENED for solver evidence.** The existing
three result directories were built with `data.mass[0] == -1.0` and are barred
from comparisons. Correctly initialized current-environment moving solves pass
with both original Fatrop and Ipopt options, but the Phase 0 gate now requires
a corrected main-equivalent builder, positive-mass/gravity-target tests and
new clean-prefix artifacts. This does not roll back the isolated Phase 1--4
acceptance; it blocks Phase 6 baseline comparison until repaired.

- **Goal:** prove clean installation, model loading, and at least one supported
  baseline solve without changing the baseline mathematics.
- **Non-goals:** no RoLoMa code, algorithm tuning, or hidden tolerance changes.
- **Inputs:** baseline tag, README, environment YAML, four-axis defaults and
  current solver options.
- **Outputs:** reviewed lock, headless smoke runner, raw logs, manifest, and
  `phase_00.md`.
- **Files:** README/environment lock, `experiments/baseline_smoke.py`, stdlib
  unittest smoke tests, and reproduction documentation; `main.py` unchanged.
- **Mathematics:** record existing MPC behavior only; make no RoLoMa claim.
- **Tests:** actual clean-prefix install; imports; dimensions/frames; one-step
  Fatrop/Ipopt; static stand and original default probes.
- **Acceptance:** clean install succeeds; dimensions match; at least one
  unmodified-algorithm smoke returns explicit success with total constraint
  violation `<=1e-3`; default success or failure is saved completely.
- **Risks:** transitive dependencies, Fatrop return status, baseline
  infeasibility.
- **Rollback:** revert the Phase 0 commit and remove only new smoke/lock files.
- **Report:** environment and commands, all solver logs, residuals, files,
  unresolved failures, diff review, Phase 1 entry.

### Phase 1 — Model, dynamics, and contact units

- **Goal:** validate the six-axis model, manifold, RNEA, Jacobians, limits, and
  four-sided friction pyramid.
- **Non-goals:** no trajectory NLP or SUF.
- **Inputs:** B2+Z1 URDF/SRDF and paper Eqs. (1), (2), (5)–(11).
- **Outputs:** model adapter, constraint generators, task/contact types, tests.
- **Files:** `roloma/model.py`, `roloma/constraints.py`, `tasks/spec.py`, model
  and contact tests, traceability documentation.
- **Mathematics:** `M a+h=S^T tau+J_s^T lambda+J_e^T f`; four-sided inner
  pyramid; `S=[0 I]`.
- **Tests:** `nq/nv`; frames; integrate/difference; RNEA matrix identity;
  Jacobian finite differences; URDF bounds; inside/outside pyramid points;
  contact indexing.
- **Acceptance:** `nq=25,nv=24,nj=18,nf=15`; manifold error `<=1e-10`;
  RNEA/Jacobian error `<=1e-8`; all classifications and tests pass.
- **Risks:** force sign, Jacobian frame, quaternion order, fixed-frame parent.
- **Rollback:** revert the independent adapter commit; baseline dynamics stay
  untouched.
- **Report:** conventions, dimensions, tolerances, residuals, deviations, and
  Phase 2 entry.

### Phase 2 — RoLoMa NLP Problem 1

- **Goal:** implement equal-step, fixed-duration inverse-dynamics direct
  transcription for paper Eqs. (3)–(13).
- **Non-goals:** no `rho/K_lambda`, contact switches, or baseline replacement.
- **Inputs:** Phase 1 units, full-stance schedule, hard task poses, bounds,
  friction, `N` and `h`.
- **Outputs:** solver, static and four-second quasi-static tasks, trajectory and
  residual artifacts.
- **Files:** `roloma/problem1.py`, `roloma/transcription.py`, task JSON, tests,
  traceability and report.
- **Mathematics:** `q,v,tau,lambda` plus equivalent auxiliary `a`;
  `v[k+1]=v[k]+h*a[k]`; `q[k+1]=integrate(q[k],h*v[k+1])`; full-horizon RNEA,
  bounds, fixed feet, four-sided friction, zero boundary velocity; normalized
  `sum h*(||tau||^2+||lambda||^2)` objective.
- **Tests:** static balance; integration/RNEA defects; every-knot limits;
  stance/hand poses; result serialization.
- **Acceptance:** Ipopt success; equality/inequality and all bound violations
  `<=1e-6`; foot error `<=1e-5 m`; hand position/orientation errors
  `<=1e-4 m/1e-3 rad`; boundary velocity `<=1e-6`.
- **Risks:** infeasible hard task, scaling, manifold defect, auxiliary-variable
  sparsity.
- **Rollback:** remove independent Problem 1 modules/configs only.
- **Report:** hypothesis, sizes/sparsity, solver statistics, classified
  residuals, artifacts, deviations, Phase 3 entry.

### Phase 3 — NLP Problem 2 / fixed-trajectory SUF

**Execution status (2026-07-13): VERIFIED.** Static and eight-control-knot
fixed Phase 2 artifacts returned explicit Ipopt success; original-norm robust
residuals are at most `2.132e-14`; node/monolithic `rho` differs by at most
`6.671e-11 N`; controlled friction/torque reductions are monotone; an
independent 800-direction LP oracle is within `0.228%`. Input trajectory hashes
are unchanged. See `phase_03.md`; no Problem 3 work was started.

- **Goal:** compute paper SUF for a fixed trajectory without replacing it by
  direction sampling or nominal force margins.
- **Non-goals:** no trajectory changes or force-tracking reinterpretation.
- **Inputs:** fixed `q,v,tau,lambda`, foot/hand Jacobians, friction matrices,
  torque limits.
- **Outputs:** `rho`, `K_lambda[12,3]`, reconstructed `K_tau[18,3]`, active
  constraints, diagnostics.
- **Files:** `robustness/suf_problem2.py`, matrix-level node problem, SUF tests,
  configs, traceability and report.
- **Mathematics:** paper Eqs. (14)–(20), including
  `a_l^T lambda+||a_l^T K_lambda||<=b_l`, base equilibrium, the robust torque
  inequality, and maximizing `sum rho`.
- **Tests:** analytic matrix fixture; static pose; node vs monolithic solve;
  rotation invariance; reduced-friction/torque monotonicity; independent
  residual recomputation.
- **Acceptance:** explicit success; `rho>=-1e-9`; base/robust residuals
  `<=1e-6`; node/monolithic difference `<=1e-5`; reduced capability never
  increases a node by more than `1e-6`.
- **Risks:** transpose/sign/frame errors and nonunique gains.
- **Rollback:** revert `robustness/`; keep Problem 1 artifacts usable.
- **Report:** equation/dimension map, analytic and monotonicity evidence, SUF
  curve, active constraints, limits, Phase 4 entry.

### Phase 4 — NLP Problem 3 / SUF trajectory optimization

**Execution status (2026-07-13): PARTIALLY VERIFIED.** The reference Eq. (22)
joint solve and independent comparison pass all correctness/non-worsening
gates. Independent NLP1/NLP3 sums are both `360.581395207 N`; the planned 1%
improvement is not supported on the fixed-base, knotwise hard-pose task. No
task data or weights were changed after observing this result.

- **Goal:** combine Problems 1 and 2 exactly as paper Eqs. (21)–(22).
- **Non-goals:** no Phase 7 objective or unreported secondary pose objective.
- **Inputs:** Problem 1 task/solution and Problem 2 warm start.
- **Outputs:** robust trajectory, gain variables, independent Problem 2 check,
  P1/P3 comparison.
- **Files:** `roloma/problem3.py`, configs/tests, comparison runner, docs.
- **Mathematics:** union of Problem 1/2 variables and constraints; reference
  objective is only `maximize sum rho`.
- **Tests:** fixed-trajectory reduction to Problem 2; disabled-SUF consistency
  with Problem 1; independent analysis; deterministic repeat.
- **Acceptance:** Phase 2/3 tolerances hold; independent/joint `rho` differs by
  at most `1e-4`; total P3 SUF is not below P1 minus `1e-4`; at least one task
  improves `>=1%`; repeat difference `<=1e-6`.
- **Risks:** NLP scale, Hessian cost, initialization, underdetermined objective.
- **Rollback:** revert Problem 3; Problems 1/2 remain runnable.
- **Report:** size, timing, residuals, SUF gain, failed starts, paper timing
  context, Phase 5 entry.

### Phase 5 — Prescribed contact switching

- **Goal:** reproduce Sec. 3.5 and the right-hind-foot-lift SUF trend.
- **Non-goals:** no automatic contact discovery, complementarity, or impacts.
- **Inputs:** 2 s / 50 Hz task; initial four-foot stance; middle right-hind
  swing; fixed gripper.
- **Outputs:** stance-phase targets, P1/P2/P3 switching results and comparison.
- **Files:** contact schedule/task modules, JSON, switching tests/runner/docs.
- **Mathematics:** fixed stance foot and friction; swing `lambda=0` and matching
  `K_lambda=0`; reconstruct `K_tau` through Eq. (17).
- **Tests:** boundary indices; stance targets; swing zero force/gain block;
  continuous state; documented no-impact approximation.
- **Acceptance:** swing force/gain infinity norms `<=1e-8`; stance error
  `<=1e-5 m`; prior residual gates hold; swing mean SUF at least 5% below
  adjacent stance mean.
- **Risks:** switch convention, omitted impacts, nondiscriminating task.
- **Rollback:** remove switching extensions/config; static Problems 1–3 stay.
- **Report:** full schedule, convention, force/SUF plots, residuals, trend and
  Phase 6 entry.

### Phase 6 — MuJoCo disturbances and comparisons

- **Goal:** compare baseline, Problem 1, Problem 2 analysis, and Problem 3 under
  a common contact simulation protocol.
- **Non-goals:** no hardware claim and no sampled-direction metric called SUF.
- **Inputs:** saved trajectories, model, approved `mujoco==3.10.0`, seeds 0–9.
- **Outputs:** undisturbed and pulsed-disturbance rollouts, failure thresholds,
  raw data, plots, manifests.
- **Files:** reviewed dependency pin, `simulation/mujoco_backend.py`, controller
  and disturbance modules, runner, model-conversion assets, docs.
- **Mathematics:** 400 Hz feedforward-plus-PD tracking; mass-diagonal gain
  scaling with `zeta=1` and fixed natural-frequency search; SUF remains an
  offline Problem 2/3 output.
- **Tests:** model/actuator mapping; units/frames; nominal replay; deterministic
  seed; force direction/duration; serialization.
- **Acceptance:** nominal joint/gripper RMS `<=0.05 rad/0.01 m`; stance slip
  `<=0.02 m`; all 10 paired seeds; P3 tested-direction failure-threshold median
  not below P1, one task improves `>=5%`, and at least 8/10 pairs do not drop.
- **Risks:** conversion, contact parameters, controller mismatch, dependency.
- **Rollback:** remove MuJoCo pin/simulation/assets; offline methods remain.
- **Report:** dependency approval/license/rollback, mapping, calibration, every
  seed, failures/statistics, paper-hardware differences, Phase 7 entry.

Failure is base height `<0.35 m`, absolute roll/pitch `>30 deg`, stance slip
`>0.03 m`, or gripper error `>0.05 m` for `>=0.25 s`.

### Phase 7 — Research improvement: minimum-over-time SUF

- **Goal:** improve the trajectory's minimum `rho` without relabelling the
  method as reference RoLoMa.
- **Non-goals:** no changes to reference Problems 1–3.
- **Inputs:** Problem 3 solution and the same tasks/simulation protocol.
- **Outputs:** separate method/config, ablation, minimum/total SUF and simulation
  comparison.
- **Files:** `research/min_suf.py`, independent config/tests/runner/docs.
- **Mathematics:** add `rho_min<=rho[k]`; first maximize `rho_min`, then require
  `rho_min>=rho_min_star-1e-6` and maximize `sum rho`.
- **Tests:** minimum variable matches the array minimum; both stages preserve
  constraints; one-node equivalence; reference P3 regression.
- **Acceptance:** P3 feasibility holds; minimum not below P3 minus `1e-4`; one
  task improves minimum `>=5%`; at least 8/10 simulation pairs do not drop.
- **Risks:** total-SUF tradeoff, compute time, nondiscriminating task.
- **Rollback:** revert independent research commit; reference results remain.
- **Report:** hypothesis/equations, ablation, minimum/total tradeoff, timing,
  simulation statistics, limitations and follow-up.

## 6. Experiment matrix and result format

Canonical tasks are static full stance, a wheel/lever-inspired hard hand path,
right-hind contact switching, and crawl-plus-manipulation. Inspired tasks are
labelled **APPROXIMATION**. Paper values are context, not B2+Z1 targets.

Every result directory contains `manifest.json`, `config.json`,
`raw_result.npz`, `residuals.json`, and `solver.log`. Missing required fields or
raw artifacts fails the phase.

## 7. Known unknowns and approvals

- Original ANYmal+Kinova assets and controller parameters are unavailable.
- Ferrolho et al. (2020) must be consulted before accepting Problem 2.
- MuJoCo 3.10.0 requires a separate Phase 6 dependency approval documenting
  reason, Apache-2.0 license, compatibility, and rollback.
- Functional implementation begins only after this documentation is reviewed.
