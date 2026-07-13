# Reproduction Risk Register

| ID | Risk | Probability | Impact | Trigger | Mitigation | Owner/status |
|---|---|---|---|---|---|---|
| R-01 | Wrong sign, transpose, or frame in Eqs. (16)–(19) | Medium | Critical | Analytic, rotation, or monotonicity tests fail | Implement a matrix-level oracle, independently recompute every robust residual, consult the cited 2020 derivation before Phase 3 acceptance | Reproduction lead / OPEN |
| R-02 | ANYmal+Kinova results do not transfer numerically to B2+Z1 | High | High | SUF magnitudes differ from paper plots | Accept equation/trend reproduction; label absolute comparisons NOT VERIFIED; add a separate track if original assets arrive | Project lead / ACCEPTED LIMITATION |
| R-03 | Original baseline does not converge | High | High | Solver status remains failure or violation exceeds `1e-3` | Preserve failure logs, add a non-visual smoke configuration without changing the algorithm, mark Phase 0 BLOCKED if no supported configuration succeeds | Baseline lead / ACTIVE |
| R-04 | Task geometry/controller data are unavailable | High | High | Exact paper trajectory cannot be reconstructed | Use versioned canonical B2+Z1 tasks and publish all parameters; never claim exact hardware reproduction | Experiment lead / ACTIVE |
| R-05 | Problem 3 is poorly scaled or too slow | Medium | High | Ipopt restoration failure, excessive iterations, or memory pressure | Normalize torque/contact terms, warm-start from Problems 1/2, inspect sparsity and residuals before testing Fatrop | Optimization lead / OPEN |
| R-06 | Quaternion transcription is implemented as Euclidean addition | Medium | Critical | Unit quaternion drift or integration test failure | Centralize Pinocchio `integrate/difference`; forbid direct quaternion subtraction in reproduction modules | Dynamics lead / MITIGATED FOR PHASE 2; max norm error `0` in accepted runs |
| R-07 | Swing/contact indices are inconsistent at switches | Medium | High | Nonzero swing force, duplicated/missing stance constraints | Define one knot/control convention, validate every boundary, serialize the complete schedule | Contact lead / OPEN |
| R-08 | MuJoCo model/controller mismatch dominates robustness results | High | High | Large nominal tracking error or uncommanded slip | Gate disturbed experiments on undisturbed tracking, record model conversion and controller calibration, compare paired seeds only | Simulation lead / DEFERRED TO PHASE 6 |
| R-09 | Direction samples are mislabeled as SUF | Medium | High | Reports use sampled minimum as `rho` | Reserve `SUF` for Problem 2/3 output; name simulation metric `tested_direction_failure_threshold` | All / POLICY |
| R-10 | Results cannot be traced to code/config | Medium | Critical | Missing manifest, raw data, seed, or solver log | Fail serialization tests and phase acceptance when any required manifest field is absent | Reproduction lead / VERIFIED FOR PHASE 2 with hash-checked load and replay; remains active globally |
| R-11 | Dependency changes break baseline | Low | High | clean baseline smoke changes after a lock/update | Separate dependency approval, lock builds, run regression smoke, document rollback | Environment lead / OPEN |
| R-12 | Current staged user work is overwritten | Low | High | unexpected diff in AGENTS.md/PDF/plan | Preserve staged content, review staged and unstaged diffs before every commit | Reproduction lead / ACTIVE |
| R-13 | SO(3) logarithm exact Hessian returns NaN near zero error | Medium | High | Ipopt `Invalid_Number_Detected` in hand-pose tasks | Use documented limited-memory BFGS, retain failure log, and keep independent orientation residual checks | Optimization lead / MITIGATED FOR PHASE 2 |

## Escalation rules

- A critical mathematical test failure blocks the corresponding phase.
- A solver return without explicit success is not convergence.
- A phase may be marked `BLOCKED`, but later work requires a report and project
  lead approval; blocking must never be hidden by relaxing tolerances.
- Any new dependency, original-asset substitution, or out-of-scope component
  requires a new decision entry before implementation.
