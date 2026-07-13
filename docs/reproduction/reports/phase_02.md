# Phase 02 Report — RoLoMa NLP Problem 1

Date: 2026-07-13

Status: **VERIFIED** for the repository-native full-stance B2 + Z1 tasks.
Original ANYmal+Kinova numerical reproduction remains **NOT VERIFIED**.

## Implementation hypothesis

The verified Phase 1 manifold, inverse-dynamics, Jacobian, and friction units
can form paper NLP Problem 1 without modifying the online baseline. An explicit
acceleration variable is algebraically equivalent to the paper's finite
difference acceleration and preserves local sparsity. Hard task poses plus
full-horizon physical bounds should produce independently verifiable static and
four-second feasible trajectories.

## Requirement audit

| Requirement | Evidence | Status |
|---|---|---|
| Offline inverse-dynamics direct transcription | `Problem1Transcription`; equal fixed steps and no MPC input | VERIFIED |
| `q,v,tau,lambda` variables | public Opti matrices plus serialized NPZ arrays; auxiliary `a` documented in D-012 | VERIFIED |
| State/control bounds and zero boundary velocity | full-knot/full-control constraints and independent residuals | VERIFIED |
| Hand task and stance-foot constraints | static and knotwise simple standing reach tests | VERIFIED |
| Swing-foot zero contact force | inactive-contact equality and successful three-stance-foot unit solve with exact zero swing force | VERIFIED at unit level |
| Friction and inverse-dynamics defects | every active control knot; independently recomputed | VERIFIED |
| Configurable regularization | schema-v2 `objective.torque_weight/contact_force_weight` | VERIFIED |
| Configured numerical gates | schema-v2 `acceptance_thresholds`, shared by runner, manifest, and replay | VERIFIED |
| Complete save and solver log | manifest/config/residuals/NPZ/Ipopt log with hashes | VERIFIED |
| Serialization and replay | hash-checked loader; headless residual replay; optional MeshCat display | VERIFIED |
| Same-config repeatability | two 4 s reach solves; all saved array maximum differences exactly `0.0` | VERIFIED |
| Result isolation | baseline `results/phase_00`, NLP1 `results/phase_02*`, distinct manifest method names | VERIFIED |
| Prohibited work | no SUF symbols, no MPC-output substitution, no disabled dynamics, no valve/bucket task | VERIFIED by code/config review |

## Mathematical basis and implementation

- Sec. 3.2 / Eqs. (3)–(4): equal-step direct transcription with `M=N+1` state
  knots and `N` control intervals;
- Eqs. (5)–(7): actuated position, generalized velocity, and actuator-torque
  bounds at every applicable knot;
- Sec. 3.3.2: `v[0]=v[N]=0`;
- Eq. (8): fixed stance feet and configured hand SE(3) poses;
- Eqs. (9)–(11): four-sided inner friction pyramid, retaining the accepted
  closed `f_n>=0` **APPROXIMATION**;
- Eqs. (12)–(13): full-horizon RNEA and semi-implicit
  `v[k+1]=v[k]+h*a[k]`, `q[k+1]=integrate(q[k],h*v[k+1])`.

The direct quaternion variable has an explicit unit-norm equality unless a
task fixes the full base pose. The one-segment static case removes pose rows
already implied by fixed initial configuration and zero boundary velocities;
the same poses are still independently checked. D-012 records the dimensionless
`sum h*(w_tau||tau/tau_limit||^2+w_lambda||lambda/(m*g/4)||^2)` objective.
Both weights are configured; accepted configs use `1.0`. D-013 records the task
constraints and limited-memory BFGS solver choice.

## Files

Added:

- `roloma/transcription.py`, `roloma/problem1.py`;
- `tasks/problem1.py`;
- `tasks/configs/problem1_static.json`;
- `tasks/configs/problem1_quasistatic_4s.json`;
- `experiments/problem1.py`;
- `experiments/problem1_replay.py`;
- `tests/test_problem1.py`;
- this report.

Changed:

- `roloma/model.py`: symbolic SO(3) hand-orientation residual helper;
- `roloma/__init__.py`, `tasks/spec.py`;
- `tests/test_model_dynamics.py`;
- `PLANS.md` execution status;
- `ARCHITECTURE.md`, `DECISIONS.md`, `ENVIRONMENT.md`,
  `EXPERIMENT_PROTOCOL.md`, `PAPER_TRACEABILITY.md`, `RISKS.md`, and
  `STATUS.md`.

Removed: none. Baseline `main.py`, `optimization/`, `dynamics/`, and
`utils/robot.py` changes: none. Dependencies changed: none.

## Post-hoc Phase 0 impact audit (2026-07-13)

Problem 1 is not affected by the Phase 0 smoke-runner mass error. Its model is
the six-axis `RoLoMaModel`, which computes total mass directly; the objective's
`m*g/4` normalization therefore used `77.2682698300042 kg`, not `-1.0`.
Problem 1 neither imports `baseline_smoke` nor loads `results/phase_00`.
Accepted trajectories and residuals require no rerun for this erratum. The
report's result-isolation claim remains valid, while the current Phase 0
directories are now excluded from future comparisons.

## Commands and tests

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase2 \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m unittest discover -s tests -v
```

Result: **24 tests passed** in 14.547 s. This includes all Phase 0/1
regressions, the new SO(3) helper check, static solver success, variable shapes,
semi-implicit and RNEA defects, every bound/friction category, stance/hand and
boundary constraints, a nontrivial four-second solve, explicit swing-zero
force, deterministic repeat, manifest/NPZ serialization, hash verification,
headless replay, and a feasibility-only zero-weight objective check.

Accepted experiments were launched with:

```bash
python -m experiments.problem1 \
  --config tasks/configs/problem1_static.json \
  --output-dir results/phase_02_revision/static

python -m experiments.problem1 \
  --config tasks/configs/problem1_quasistatic_4s.json \
  --output-dir results/phase_02_revision/reach_4s

python -m experiments.problem1_replay \
  --output-dir results/phase_02_revision/static

python -m experiments.problem1_replay \
  --output-dir results/phase_02_revision/reach_4s
```

`results/` is ignored; every directory contains `manifest.json`, `config.json`,
`raw_result.npz`, `residuals.json`, and the Ipopt `solver.log`.

## Solver and numerical results

Both accepted runs used seed 0 and Ipopt 3.14.17 via CasADi 3.6.7 with
limited-memory BFGS. Wall time below is the solve call and excludes model/NLP
construction.

| Metric | Static, 0.2 s / 1 segment | Quasi-static, 4 s / 8 segments |
|---|---:|---:|
| Solver status | `Solve_Succeeded` | `Solve_Succeeded` |
| Objective | `0.8470904768` | `16.9361146628` |
| Iterations | 6 | 7 |
| Wall time | 0.0440 s | 0.6082 s |
| Variables / constraints / Jacobian nnz | 152 / 268 / 1,508 | 873 / 1,531 / 12,531 |
| Independent primal feasibility | `2.842e-14` | `1.421e-13` |
| Maximum equality residual | `2.842e-14` | `1.421e-13` |
| Maximum inequality violation | `0` | `0` |
| Joint-position violation | `0` | `0` |
| Velocity-limit violation | `0` | `0` |
| Torque-limit violation | `0` | `0` |
| Friction violation | `0` | `0` |
| Configuration defect | `1.444e-34` | `2.220e-16` |
| Velocity defect | `4.965e-36` | `6.939e-18` |
| RNEA residual | `2.842e-14` | `1.421e-13` |
| Stance-foot error | `0` | `1.110e-16 m` |
| Hand position error | `1.734e-47 m` | `4.441e-16 m` |
| Hand orientation error | `2.129e-17 rad` | `2.094e-16 rad` |
| Boundary velocity | `2.031e-35` | `7.862e-18` |

The quasi-static trajectory additionally has fixed-base error `9.328e-18`,
maximum base velocity `1.419e-16`, maximum joint velocity `0.0511 rad/s`, and
maximum acceleration `0.0420 rad/s^2`. Thus its task label is numerically
consistent. Its target is generated from a smooth B2+Z1 arm displacement and
is an **APPROXIMATION**, not a paper trajectory.

Both configs explicitly set objective weights to `1.0/1.0` and acceptance
thresholds to equality/inequality `1e-6`, stance `1e-5 m`, hand position
`1e-4 m`, hand orientation `1e-3 rad`, and boundary velocity `1e-6`. Both
manifests report `accepted=true`. Headless replay checked every artifact hash,
reloaded all knots, and reproduced every saved residual exactly (maximum delta
`0.0`). Two independent runs of the 4 s config both returned
`Solve_Succeeded`; maximum differences for `q`, `v`, `a`, `tau`, and `lambda`
were each `0.0`.

Important failed attempts were retained rather than relabelled:

- exact Hessian: `Invalid_Number_Detected`, 96 iterations, objective
  `13.2612`, wall time 2.294 s, residual `3.363e-3`; Pinocchio SO(3) `log3`
  returned a NaN Hessian entry;
- knotwise hand path before adding its declared fixed-base task constraint:
  `Maximum_Iterations_Exceeded`, 1500 iterations, objective `16.2538`, wall
  time 11.778 s, residual `7.035e-8`. Despite small residuals, this is not
  solver success and was rejected.

## Artifact and reproducibility inspection

The accepted manifests record the parent commit
`5b33c100b54e82f449655fba4202e6f953d764c0` with `git_dirty=true`, the source
configuration path, seed, solver/version/status, objective, iterations, solve
time, all classified residuals, machine/Python versions, output hashes, and
raw array shapes. This is the expected pre-commit phase-report state; the Phase
2 implementation is the coherent phase commit containing this report.

## Diff self-review

- baseline algorithms and defaults are untouched;
- every control interval has RNEA, torque, and friction constraints;
- every state knot has joint/velocity bounds; the final state is included;
- objective weights and numerical gates come from the saved config rather than
  runner constants;
- configuration propagation uses Pinocchio manifold operations, never direct
  quaternion addition;
- nominal dynamics contain only 12 point-foot forces and zero hand disturbance;
- the residual report is recomputed from arrays and does not reuse Opti values;
- generated results/caches remain ignored and no large binary is staged;
- baseline and Problem 1 result roots and method identifiers remain separate;
- finite disturbance directions, `rho`, `K_lambda`, and `K_tau` were not added.

## Limitations and unresolved issues

- The zero-force swing branch is verified with a three-stance-foot unit solve;
  a multi-phase make/break contact schedule remains Phase 5 work.
- The 4 s task uses eight segments (2 Hz), not the paper's 50/100 Hz benchmark,
  and fixes the base. It proves the formulation on a nontrivial full-stance
  task, not paper solve time or trajectory reproduction.
- Result manifests necessarily identify the Phase 1 parent commit and dirty
  Phase 2 worktree because artifacts were generated before the coherent phase
  commit. Rerunning the recorded commands after commit produces clean hashes.
- Problem 2/SUF and Problem 3 remain **NOT IMPLEMENTED**.

## Rollback

Revert the Phase 2 commit. New solver/task/runner files are isolated; revert the
small model orientation helper and task flag with the same commit. No baseline
algorithm or dependency requires rollback.

## Next entry condition

Phase 2 acceptance gates are met. Before Phase 3 can be accepted, obtain and
verify the Ferrolho et al. (2020) derivation behind paper Eqs. (16)–(19), then
implement fixed-trajectory Problem 2 against the saved `q/v/a/tau/lambda`
contract without altering the Phase 2 trajectory.
