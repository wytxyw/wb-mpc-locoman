# Phase 04 Report — Joint RoLoMa NLP Problem 3

Date: 2026-07-13

Status: **PARTIALLY VERIFIED**. The implementation, same-task feasibility,
independent SUF cross-check, non-worsening gate, deterministic repeat, artifact
generation, and full regression suite pass. The predefined 1% improvement gate
does not: NLP1 and NLP3 have equal independent SUF to numerical precision.

## Post-hoc Phase 0 impact audit (2026-07-13)

Problem 3 is not affected by the Phase 0 smoke-runner mass error. It composes
the independently isolated Problem 1/2 implementations, uses their positive
`RoLoMaModel.mass`, and regenerates its own NLP1/SUF warm starts. It does not
load a Phase 0 baseline result. Existing feasibility, independent-SUF and
non-worsening conclusions therefore remain valid. Only a future comparison
against the original wb-mpc baseline is blocked pending corrected Phase 0
artifacts.

## Pre-implementation hypothesis

The accepted Phase 2 standing-reach task has hard stance/base/hand constraints
but retains internal whole-body redundancy. Adding the tested Phase 3
`rho/K_lambda` variables and robust constraints to the same direct
transcription should allow the optimizer to redistribute posture, nominal
torques, and nominal contact forces while completing exactly the same task.
With the Phase 2 solution and its fixed-trajectory Problem 2 response as a warm
start, the joint formulation should preserve feasibility and should not reduce
the independently evaluated `sum rho`. Whether it improves by the planned 1%
gate is an experimental question; no weight tuning or data deletion will be
used to force that outcome.

## Paper mapping and dimensions

Paper Eq. (21) defines the union of Problem 1 and Problem 2 variables. For the
repository's `M=N+1` state/control convention this is

```text
xi_3 = {q_k,v_k}_{k=0}^N
       union {a_k,tau_k,lambda_k,rho_k,K_lambda,k}_{k=0}^{N-1}.
```

The explicit `a_k in R^24` is the accepted D-012 auxiliary equivalent of the
paper's finite-difference acceleration. Per control knot, the new Phase 4
variables beyond Problem 1 are `rho_k in R` and
`K_lambda,k in R^(12x3)`, or 37 scalars. `K_tau,k in R^(18x3)` remains a
reconstructed output, not a decision variable. Problem 3 enforces the complete
union of paper Eqs. (5)–(19): all Problem 1 feasibility/task/dynamics rows plus
`rho>=0`, robust friction, floating-base response equilibrium, reconstructed
torque response, robust actuator limits, and zero swing response blocks.

Paper Eq. (22) is `maximize sum_k rho_k`. To make units and optional
regularization unambiguous, D-015 records the minimization form

```text
F0       = robot_weight / 4,
J_suf    = -w_suf sum_k rho_k/F0,
J_tau    =  w_tau sum_k h ||tau_k/tau_max||^2,
J_lambda =  w_lambda sum_k h ||lambda_k/F0||^2,
J_total  = J_suf + J_tau + J_lambda.
```

Every weight is stored in the Problem 3 JSON configuration. The reference
configuration uses `(w_suf,w_tau,w_lambda)=(1,0,0)`, so it is exactly Eq. (22)
up to a positive constant objective scaling. Raw and weighted values of all
three contributions are saved even when a configured weight is zero.

## Reuse and implementation files

No second copy of either mathematical transcription was created:

- refactored `roloma/transcription.py` only to expose its existing unweighted
  regularization expressions, solver call, and trajectory extraction for reuse;
- refactored `robustness/suf_problem2.py` so one symbolic/numeric robust-node
  builder and one result evaluator serve both Problems 2 and 3;
- added `roloma/problem3.py` only as the composition layer;
- added `tasks/problem3.py` and
  `tasks/configs/problem3_quasistatic_4s.json` for all weights/gates;
- added `experiments/problem3_compare.py` to regenerate NLP1, its independent
  Problem 2 analysis, NLP3, NLP3's independent analysis, artifacts, and the
  comparison in one command;
- added `tests/test_problem3.py` for fixed-trajectory reduction, disabled-SUF
  consistency, independent analysis, repeatability, objective decomposition,
  serialization, and Problem 1/2 regression;
- updated traceability, architecture, environment/protocol/status/risk docs and
  this report in the same change.

The original Problem 1 API/runner/configurations remain independently runnable.
No baseline algorithm, dependency, robot asset, contact schedule, task target,
or feasibility tolerance changed.

## Predefined comparison

Both methods solve `problem1_quasistatic_4s.json`. The comparison script
reports, without filtering:

- task errors: stance foot, hand position/orientation, fixed base and boundary
  velocity;
- every feasibility residual and acceptance decision under the identical
  Phase 2 thresholds;
- torque RMS, maximum absolute torque, normalized torque utilization, and
  trajectory-to-trajectory differences;
- contact-force RMS, maximum norm, per-foot values, and differences;
- joint Problem 3 `rho`, independently recomputed Problem 3 `rho`, and
  independently computed Problem 1 `rho`, including sum/minimum/mean and every
  knot;
- all objective contributions, solver status/version/iterations/time, seed,
  config, commit, and artifact hashes.

The primary robustness gate is the independent Problem 2 sum over all eight
control knots: `sum_rho_NLP3 >= sum_rho_NLP1 - 1e-4 N`. The existing plan's
strong improvement target is at least 1%. Both trajectories must independently
pass exactly the same Phase 2 feasibility thresholds, and joint/independent
NLP3 radii must agree within `1e-4 N` per knot.

## Implementation and results

### Composition and constraint preservation

`Problem3Transcription` constructs the tested `Problem1Transcription` first,
retains its `q/v/a/tau/lambda` variables and every dynamics, bound, friction,
fixed-foot, fixed-base, hand-pose, and boundary constraint, then appends
`rho/K_lambda` with the public `add_suf_node_constraints` builder. Fixed-input
Problem 2 calls that same builder. The shared builder enforces `rho>=0`,
floating-base equilibrium, reconstructed `K_tau`, robust torque/friction
inequalities, and zero swing-contact response blocks. Independent result
validation is also shared. Thus Problem 3 adds 296 variables and 600
constraints to Problem 1, exactly the eight-knot Problem 2 dimensions; it does
not copy either mathematical implementation.

The solver explicitly uses `bound_relax_factor=0`; no feasibility bound or
acceptance threshold is relaxed. The Problem 1 standalone API and
`python -m experiments.problem1` remain unchanged. A test-only fixed-trajectory
call treats the trajectory as data and invokes the shared Problem 2 reduction,
instead of adding redundant equalities to the equality-determined joint NLP.
An early development probe that added all variables as fixing equalities
returned `Not_Enough_Degrees_Of_Freedom`; it was rejected and is not an
accepted result.

### Commands actually run

Formal comparison:

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase4 \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m experiments.problem3_compare \
  --config tasks/configs/problem3_quasistatic_4s.json \
  --output-dir results/phase_04/reach_comparison
```

Problem 3 tests and full regression:

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase4 \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m unittest tests.test_problem3 -v

MPLCONFIGDIR=/tmp/matplotlib-phase4 \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m unittest discover -s tests -v
```

All 8 Phase 4 tests passed in 8.329 s. The complete suite passed all 42 tests
in 28.584 s, including all baseline, model/contact, Problem 1, and Problem 2
regressions. Fixed-trajectory reduction matched Problem 2 to `1e-8`; with the
SUF weight disabled and the two Problem 1 regularizers enabled, the static
Problem 3 objective matched Problem 1 within `1e-6`.

### Solver and residual evidence

Both formal methods used seed 0 and Ipopt 3.14.17 via CasADi 3.6.7, with
limited-memory BFGS on the CPU. Times cover solver calls only.

| Metric | NLP Problem 1 | Joint NLP Problem 3 |
|---|---:|---:|
| Status | `Solve_Succeeded` | `Solve_Succeeded` |
| Iterations | 7 | 11 |
| Wall time [s] | 0.64098 | 1.07705 |
| Variables / constraints / Jacobian nnz | 873 / 1,531 / 12,531 | 1,169 / 2,131 / 41,099 |
| Trajectory primal feasibility | `1.421e-13` | `1.279e-13` |
| Maximum equality residual | `1.421e-13` | `1.279e-13` |
| Maximum inequality violation | 0 | 0 |
| Joint / velocity / torque violation | 0 / 0 / 0 | 0 / 0 / 0 |
| Friction violation | 0 | 0 |
| Stance-foot error [m] | `1.110e-16` | `2.220e-16` |
| Hand position error [m] | `4.441e-16` | `3.331e-16` |
| Hand orientation error [rad] | `2.094e-16` | `2.611e-16` |
| Boundary velocity norm | `7.862e-18` | `2.536e-17` |

The joint NLP3 SUF residual maximum is `2.842e-14`; its independent Problem 2
re-evaluation maximum is `1.421e-14`. In both, base equilibrium is the maximum
equality residual, while robust torque, robust friction, `rho>=0`, swing
`K_lambda`, nominal torque, and nominal friction violations are all zero. The
joint and independent NLP3 radii differ by at most `7.735e-11 N`, far below
the `1e-4 N` gate. The repeated joint solve again returned
`Solve_Succeeded` in 11 iterations; maximum difference across
`q/v/a/tau/lambda/rho/K_lambda` was exactly zero, below `1e-6`.

### Objective contributions

The reference config contains all three weights and uses
`(w_suf,w_tau,w_lambda)=(1,0,0)`. Saved contributions are:

| Contribution | NLP1 | NLP3 raw | NLP3 weighted |
|---|---:|---:|---:|
| `sum rho` [N] | evaluated separately | 360.5813952067 | — |
| normalized SUF | evaluated separately | 1.9027998610 | -1.9027998610 |
| torque regularizer | 0.7698424084 | 0.7698504299 | 0 |
| contact-force regularizer | 16.1662722544 | 16.1662642342 | 0 |
| total solver objective | 16.9361146628 | — | -1.9027998610 |

The zero weighted regularizers are still saved, so a consumer never has to
infer whether a contribution was omitted. Nonzero optional regularizers are a
configured deviation and were not used for the formal result.

### Predefined NLP1/NLP3 comparison

Independent Problem 2, not the joint decision value, is the primary oracle:

| Robustness metric | NLP1 | NLP3 | Difference |
|---|---:|---:|---:|
| `sum rho` [N] | 360.58139520722676 | 360.58139520722682 | `5.68e-14` |
| minimum `rho` [N] | 44.9269604891 | 44.9269604891 | numerical zero |
| mean `rho` [N] | 45.0726744009 | 45.0726744009 | numerical zero |
| relative sum improvement | — | `1.576e-16` | `1.576e-14%` |

All eight point values are preserved in `comparison.json` and
`raw_comparison.npz`; no point was removed. The non-worsening tolerance is
`1e-4 N`, so the user-requested non-worse criterion passes. The predeclared
plan target of at least 1% does not pass.

Task geometry is effectively identical: the maximum configuration tangent,
velocity, and acceleration differences are `1.062e-15`, `3.025e-15`, and
`1.012e-14`. Force allocation differs slightly:

| Metric | NLP1 | NLP3 |
|---|---:|---:|
| Torque RMS [Nm] | 23.6105681 | 23.6106590 |
| Maximum absolute torque [Nm] | 52.0469970 | 52.0468806 |
| Maximum torque-limit fraction | 0.265409712 | 0.265409712 |
| Contact-force component RMS [N] | 109.9751415 | 109.9751142 |
| Maximum contact-force norm [N] | 210.7515312 | 210.7515961 |

Maximum pointwise torque and contact-force differences are `7.150e-4 Nm` and
`1.423e-3 N`, respectively. These small redistributions do not change the
independently evaluated SUF.

### Does the result support the expected conclusion?

**No, not the strong conclusion that joint optimization improves SUF on this
task.** It supports only the correctness and non-worsening conclusions. The
fixed base plus four fixed feet impose 18 kinematic rows, and the full hand
pose is prescribed at every moving knot. For this 18-joint robot, the observed
NLP1/NLP3 posture equality indicates that the task leaves essentially no
posture redundancy for SUF optimization; only a very small force-allocation
freedom remains. This is an evidence-based explanation, not a proof of global
uniqueness. Ipopt is a local NLP solver, and identical warm starts can also
select the same local branch. The result therefore remains
**PARTIALLY VERIFIED** rather than being retuned or selectively replaced.

The input standing-reach JSON, contact schedule, hand targets, feasibility
thresholds, friction coefficients, torque limits, and reference objective
weights were not changed after observing the zero gain.

### Artifacts, files, and reproducibility

`results/phase_04/reach_comparison` contains separate NLP1, NLP3, and both
independent Problem 2 directories; solver logs; raw trajectories, gains, and
comparison arrays; residuals; every objective contribution; SUF curves; a
comparison plot; deterministic-repeat log; and a root hash manifest. The
formal artifacts record parent commit
`59a8136bfe750f0965bac8fca98964d0e6884138` with `git_dirty=true`, because
they were generated before the coherent Phase 4 commit, matching earlier phase
artifact practice.

Added:

- `roloma/problem3.py`, `tasks/problem3.py`,
  `tasks/configs/problem3_quasistatic_4s.json`;
- `experiments/problem3_compare.py`, `tests/test_problem3.py`;
- this report.

Changed:

- `roloma/transcription.py`, `robustness/suf_problem2.py`, and
  `robustness/__init__.py` for shared, regression-tested components;
- `PLANS.md`, architecture, decisions, environment, experiment protocol,
  traceability, risk, and status documentation.

Removed: none. Dependencies added/upgraded: none. Baseline, Problem 1 task
configs, and Problem 1 standalone entry: unchanged.

### Diff self-review, limitations, and rollback

- Robust constraints and independent residual evaluation have one source in
  `robustness/suf_problem2.py`; Problem 3 only composes them with Problem 1.
- The reference objective is exactly paper Eq. (22) up to positive force
  scaling; every optional regularizer and weight is explicit and serialized.
- All Problem 1 feasibility constraints and gates are retained unchanged;
  zero bound relaxation prevents Ipopt from hiding cone violations.
- The independent SUF oracle uses formal Problem 2, not direction sampling.
- Results are the repository-native B2+Z1 **APPROXIMATION**, not the paper's
  ANYmal+Kinova task; absolute paper values and global optimality remain
  **NOT VERIFIED**.
- Generated result files remain ignored by Git but are reproducible with the
  single formal command above; plots read saved NPZ arrays only.

Rollback is to revert the coherent Phase 4 commit. The shared refactors retain
passing Problem 1/2 regression tests, so removing the new Problem 3 files is
not required to keep either earlier standalone entry runnable. No Phase 5 code
was started; execution stops at this report as requested.
