# Phase 03 Report — Fixed-Trajectory RoLoMa NLP Problem 2

Date: 2026-07-13

Status: **VERIFIED** for fixed-trajectory NLP Problem 2 on the repository-native
B2 + Z1 static and four-second Phase 2 trajectories. Original ANYmal+Kinova
absolute SUF reproduction remains **NOT VERIFIED**.

## Post-hoc Phase 0 impact audit (2026-07-13)

Problem 2 is not affected by the Phase 0 smoke-runner mass error. It consumes
only hash-checked Phase 2 trajectories and uses the same `RoLoMaModel.mass`
computed by `pin.computeTotalMass` for SUF scaling. It imports no Phase 0
trajectory or baseline force target. Existing Problem 2 artifacts and
acceptance residuals require no rerun for this erratum.

## Implementation hypothesis

For every Phase 2 control knot, fixing `q`, nominal joint torque `tau`, nominal
ground reaction force `lambda`, and the contact schedule turns paper NLP
Problem 2 into an independent convex robust-feasibility problem with a linear
objective and second-order-cone robust counterparts. The 2020 polytopic
projection construction supplies an affine lifting of the end-effector force
ball into admissible contact-force and actuator-torque space. Solving all knots
together must therefore give the same `rho` values as solving the node problems
separately, while leaving every fixed trajectory array byte-for-byte unchanged.

Planned files before implementation:

- add `robustness/__init__.py` and `robustness/suf_problem2.py`;
- add `tasks/problem2.py` and `tasks/configs/problem2_*.json`;
- add `experiments/problem2.py` and `tests/test_suf_problem2.py`;
- update reproduction traceability, architecture, experiment protocol,
  decisions, environment, risks, status, plan status, and this report.

No baseline file, Phase 2 trajectory/configuration, dependency, robot asset, or
solver stack is planned to change.

## Full derivation checked against Ferrolho et al. (2020)

The local eight-page paper *Optimizing Dynamic Trajectories for Robustness to
Disturbances Using Polytopic Projections* was checked in full, with particular
attention to Sec. V and Eqs. (16)–(34). The 2023 RoLoMa paper Sec. 3.4.2 and
Eqs. (14)–(20) were then checked against it.

At one fixed control knot, let `n_v=24`, `n_tau=18`, `n_s=12`, and disturbance
dimension `n_f=3`. The fixed nominal inverse dynamics with zero nominal hand
disturbance is

```text
M(q) a + h(q,v) = S^T tau + J_s(q)^T lambda,
```

where `S=[0_(18x6) I_18]` has shape `18x24`, `J_s` has shape
`12x24`, and the translational hand Jacobian `J_e` has shape `3x24`.
An unexpected external force `f in R^3` changes only the forces/torques needed
to retain the fixed nominal acceleration:

```text
tau+    = tau    + L_tau f,
lambda+ = lambda + L_lambda f.
```

Here the unscaled affine gains have dimensions `L_tau in R^(18x3)` and
`L_lambda in R^(12x3)`. Subtracting nominal dynamics from disturbed dynamics
gives 2020 Eq. (18):

```text
0 = S^T L_tau f + J_s^T L_lambda f + J_e^T f.
```

The SUF radius `rho in R_+` defines the isotropic ball
`{f=rho chi : ||chi||_2<=1}`. For a row `a^T x <= b` of either
the actuator polytope or the stacked friction pyramids, Cauchy–Schwarz gives

```text
max_(||chi||<=1) a^T (x + L rho chi)
  = a^T x + rho ||a^T L||_2 <= b.
```

This is the complete robust-counterpart step in 2020 Eqs. (21)–(25). The paper
then substitutes the scaled response matrices

```text
K_tau    := rho L_tau       in R^(18x3),
K_lambda := rho L_lambda    in R^(12x3),
```

which removes every bilinear `rho L` product (2020 Eqs. (26)–(28)). Therefore,
for a boundary direction `chi`, the physical adjustments are
`delta_tau=K_tau chi` and `delta_lambda=K_lambda chi`. The 2023 paper omits the
overbars used for these scaled matrices in 2020; D-014 locks the implementation
meaning. If `rho>0`, the original gains are `L_*=K_*/rho`; no gain division is
defined at `rho=0`.

Partitioning generalized columns into floating base and actuated limbs gives

```text
J_s = [J_s,base  J_s,limbs],  shapes 12x6 and 12x18,
J_e = [J_e,base  J_e,limbs],  shapes  3x6 and  3x18.
```

Since `S^T=[0;I]`, the top six rows of the scaled equilibrium yield the
explicit floating-base relation (2023 Eq. (18), 2020 Eq. (33)):

```text
J_s,base^T K_lambda + J_e,base^T rho = 0_(6x3).
```

The lower 18 rows reconstruct rather than optimize `K_tau` (2023 Eq. (17)):

```text
K_tau = -J_s,limbs^T K_lambda - J_e,limbs^T rho  in R^(18x3).
```

For `A_tau=[I;-I] in R^(36x18)` and symmetric effort limits
`b_tau=[tau_max;tau_max] in R^36`, every row must satisfy 2023 Eq. (19):

```text
a_tau^T tau + ||a_tau^T K_tau||_2 <= b_tau.
```

For active contacts, stacking the five-row inner friction pyramids produces
`A_lambda in R^(5 n_c x 12)` and `b_lambda=0`; every active row must satisfy
2023 Eq. (16):

```text
a_lambda^T lambda + ||a_lambda^T K_lambda||_2 <= b_lambda.
```

An inactive/swing foot has both fixed nominal `lambda_i=0` and the exact
`3x3` block `K_lambda[i]=0`; it has no stance friction rows. The formal decision
variables at each knot are only `rho` (one scalar) and `K_lambda` (`36`
scalars). `K_tau` is a reconstructed output. With `N` Phase 2 control knots,
paper Eqs. (14), (15), and (20) are therefore

```text
xi_2 = {rho_k, K_lambda,k}_{k=0}^{N-1},
rho_k >= 0,
maximize sum_k rho_k.
```

The terminal Phase 2 state has no nominal `tau/lambda`; consequently the SUF
curve uses `trajectory.time[:-1]` and has `N` values, as recorded in D-014.

## Nominal force versus disturbance-induced adjustment

`lambda` is the fixed Phase 2 nominal ground reaction force required by the
nominal motion with `f=0`. It must already satisfy nominal dynamics and contact
constraints and is never a Problem 2 decision variable. `K_lambda` is not an
alternative nominal force and is not added permanently: it prescribes the
direction-dependent adjustment `delta_lambda=K_lambda chi` needed only when a
boundary disturbance `f=rho chi` occurs. Thus the disturbed force is
`lambda+=lambda+K_lambda chi`. The same distinction holds between fixed
`tau` and `delta_tau=K_tau chi`. Problem 2 does not alter `q`, `v`, `a`, `tau`,
`lambda`, contact activity, foot targets, or time.

## Paper-to-variable and constraint map

| Paper item | Mathematical object | Shape per control knot | Planned symbol |
|---|---|---:|---|
| 2023 Eq. (14) | Problem 2 variables | `1 + 12*3 = 37` | `rho`, `K_lambda` |
| 2023 Eq. (15) | nonnegative radius | scalar | `rho >= 0` |
| 2023 Eq. (16) | robust friction rows | `5 n_c` SOC rows | friction robust residual |
| 2023 Eq. (17) | reconstructed torque response | `18x3` | `reconstruct_k_tau` |
| 2023 Eq. (18) | floating-base equilibrium | `6x3` equality | base equilibrium residual |
| 2023 Eq. (19) | robust torque limits | `36` SOC rows | torque robust residual |
| 2023 Eq. (20) | fixed-trajectory objective | scalar | `maximize sum(rho)` |
| Sec. 3.5 | swing response is zero | `3x3` per swing foot | exact zero block equality |

For fixed nominal data, each cone margin `m=b-a^T x` is a constant and the
implementation rejects a negative margin before solving. Ipopt receives each
exact SOC `||u||_2<=m` as the algebraically equivalent differentiable
constraint `u^T u<=m^2`. Independently recomputed reports evaluate the original
unsquared norm form, so a misleading squared residual cannot pass acceptance.
Direction sampling is used only as an
**APPROXIMATION** test oracle based on independent directional linear programs;
it is not the implementation of Eqs. (14)–(20) and will never be labelled SUF.

## Implementation and evidence

### Implemented scope

`robustness.suf_problem2.analyze_suf` accepts a hash-checked Phase 2
`TrajectoryResult`, reconstructs fixed Jacobians at all `N` control knots, and
solves either the monolithic Eq. (20) problem or independent node problems.
The formal implementation includes `rho>=0`, `K_lambda`, the `6x3`
floating-base equilibrium, all 36 actuator robust rows, all active-contact
friction robust rows, exact zero `K_lambda` swing blocks, Eq. (17) `K_tau`
reconstruction, active-row diagnostics, and independent original-norm
residuals. The input arrays are neither optimization variables nor writable
outputs.

The runner saves `time/rho/K_lambda/K_tau`, active constraint rows and slacks to
NPZ; JSON config/residual/manifest files; the complete Ipopt log; and a PNG SUF
curve generated from the saved NPZ. The manifest hashes the Phase 2 input before
and after analysis. It also carries the fixed trajectory's joint, torque,
friction, and hand-task residuals.

### Tests and sanity evidence

The required three sanity checks all passed:

1. **Reduced friction:** with torque limits scaled by `10` to isolate a
   friction-controlled static case, changing the friction coefficient scale
   from `1.0` to `0.5` reduced `rho` from `112.2552111 N` to
   `80.5467701 N`; it did not increase.
2. **Reduced torque limits:** with friction coefficients scaled by `10` to
   isolate a torque-controlled static case, changing torque-limit scale from
   `1.0` to `0.8` reduced `rho` from `44.9318561 N` to
   `32.7000144 N`; it did not increase.
3. **Independent direction oracle:** 800 Fibonacci-sphere directions were each
   solved as an independent LP with pointwise `delta_lambda/delta_tau`. The
   sampled worst direction was `45.0341540 N`, `0.2277%` above the formal
   `44.9318561 N`. A finite direction set is an **APPROXIMATION** upper bound on
   the continuous worst direction and is only a test oracle.

Additional passing tests cover an analytic matrix fixture with `rho*=1`, exact
`rho/K` shapes, explicit nonnegative radius, floating-base and robust residuals,
response-coordinate rotation invariance, exact zero swing `K_lambda` block,
fixed-array immutability, artifact/hash/curve serialization, and node versus
monolithic equivalence. On the eight-knot trajectory, the maximum absolute
node/monolithic `rho` difference was `6.671e-11 N`, below the `1e-5 N` gate.

The exact full-suite command was:

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase3 \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m unittest discover -s tests -v
```

Result: **34 tests passed in 19.435 s**. The Phase 3-only suite contained 10
tests; all earlier baseline, model/contact, and Problem 1 regressions also
passed.

### Formal experiment commands and solver results

```bash
python -m experiments.problem2 \
  --config tasks/configs/problem2_static.json \
  --output-dir results/phase_03/static

python -m experiments.problem2 \
  --config tasks/configs/problem2_quasistatic_4s.json \
  --output-dir results/phase_03/reach_4s
```

Both used seed 0 and Ipopt 3.14.17 via CasADi 3.6.7 on x86_64, an AMD Ryzen 9
7940H with 16 logical CPUs. The solve was CPU-only; no GPU was used.
`wall time` covers only the solve call. Ipopt's default constraint-bound
relaxation was explicitly set to zero: a recorded probe with the default
`1e-8` relaxation had
`Solve_Succeeded` but an independently measured unsquared torque-cone violation
of `2.323e-5`, so it was correctly rejected and is not an accepted result.

| Metric | Static, 1 control knot | Quasi-static, 8 control knots |
|---|---:|---:|
| Solver status | `Solve_Succeeded` | `Solve_Succeeded` |
| Objective `sum rho` | `44.9318560541 N` | `360.5813952072 N` |
| Iterations | 7 | 10 |
| Wall time | `0.01049 s` | `0.06123 s` |
| Variables / constraints / Jacobian nnz | 37 / 75 / 2,287 | 296 / 600 / 18,296 |
| `rho` min / mean / max [N] | 44.931856 / 44.931856 / 44.931856 | 44.926960 / 45.072674 / 45.226360 |
| Primal feasibility | `7.105e-15` | `2.132e-14` |
| Maximum equality residual | `7.105e-15` | `2.132e-14` |
| Maximum inequality violation | `0` | `0` |
| Floating-base equilibrium residual | `7.105e-15` | `2.132e-14` |
| `K_tau` reconstruction residual | `0` | `0` |
| Torque robust violation | `0` | `0` |
| Friction robust violation | `0` | `0` |
| `rho>=0` violation | `0` | `0` |
| Swing `K_lambda` residual | `0` | `0` |
| Fixed joint/torque/friction violation | `0 / 0 / 0` | `0 / 0 / 0` |
| Fixed hand position/orientation error | `1.734e-47 / 2.129e-17` | `4.441e-16 / 2.094e-16` |

The saved four-second SUF curve is:

| Time [s] | 0.0 | 0.5 | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 | 3.5 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `rho` [N] | 44.926960 | 44.938269 | 44.978984 | 45.035884 | 45.100659 | 45.163114 | 45.211165 | 45.226360 |

At every accepted knot, torque row 32 is limiting to approximately `9e-10`
slack. With `A_tau=[I;-I]`, this is the lower limit of zero-based actuator 14
(the fifteenth actuated joint). Friction row 7 is the smallest friction slack,
but its slack remains `40.60–43.98 N`, so the accepted trajectories are
torque-limited rather than friction-limited.

The input hashes are unchanged:

- static NPZ: `b5db98f9...e2ef6d9` before and after;
- four-second NPZ: `948ee564...e2ef6d9` before and after.

The full hashes are in the result manifests. This is direct evidence that
Problem 2 did not modify the fixed trajectory to improve SUF.

Both manifests record parent commit
`88d98c0c4adcb05b450fcfdd84543f1c3641eb45` with `git_dirty=true`, because the
accepted artifacts were necessarily generated before the coherent Phase 3
commit. This matches the Phase 2 artifact convention; rerunning the recorded
commands after the phase commit updates only reproducibility metadata and
timing, not the fixed mathematical inputs.

### Files

Added:

- `robustness/__init__.py`, `robustness/suf_problem2.py`;
- `tasks/problem2.py`, `tasks/configs/problem2_static.json`,
  `tasks/configs/problem2_quasistatic_4s.json`;
- `experiments/problem2.py`, `tests/test_suf_problem2.py`;
- this report.

Changed: `PLANS.md`, `docs/reproduction/ARCHITECTURE.md`, `DECISIONS.md`,
`ENVIRONMENT.md`, `EXPERIMENT_PROTOCOL.md`, `PAPER_TRACEABILITY.md`, `RISKS.md`,
and `STATUS.md`.

Removed: none. Baseline and Phase 2 algorithms/configurations: unchanged.
Dependencies: none added or upgraded.

### Limitations

- The accepted trajectory is the repository-native B2 + Z1
  **APPROXIMATION**, not the paper's ANYmal+Kinova valve trajectory; absolute
  paper SUF values and solve times remain **NOT VERIFIED**.
- The curve has eight control knots at 2 Hz because that is the fixed Phase 2
  artifact. There is deliberately no fabricated terminal SUF without terminal
  `tau/lambda`.
- The metric assumes unchanged nominal acceleration under the disturbance and
  affine force/torque adjustment, exactly as in the checked 2020 derivation. It
  is a planning capability metric, not closed-loop or hardware verification.
- The swing gain branch is **VERIFIED at unit level** on a three-stance-foot
  static fixture; a make/break multi-phase trajectory remains Phase 5.
- Response matrices can be nonunique even when `rho` is unique. Diagnostics
  therefore interpret active physical inequalities, not individual gain
  entries as unique controllers.

### Diff self-review and rollback

- Problem 2 imports fixed Phase 2 artifacts through the existing hash-checking
  loader and never exposes `q/v/a/tau/lambda` as decision variables;
- nominal `lambda/tau` and disturbance-induced adjustments are separate in
  API, equations, arrays, and report;
- the formal residual checker uses original norms and reconstructs all
  Jacobians independently of Opti constraint values;
- direction sampling exists only under `tests/` and is explicitly named an
  **APPROXIMATION** oracle;
- curve data come from saved NPZ, with no manual plot-data editing;
- generated results/caches remain ignored; no large binary is staged;
- no baseline algorithm, Phase 2 input/config, dependency, or robot asset was
  modified.

Rollback is removal/reversion of the isolated `robustness/`, Problem 2 runner,
configs/tests, and associated documentation. Problems 0–1 remain runnable.

Phase 3 acceptance criteria are met. The Phase 4 entry condition is an accepted
fixed-trajectory result with original-norm robust residuals below `1e-6`; this
condition is now **VERIFIED**. Per the user's instruction, work stops here and
NLP Problem 3 is not started.
