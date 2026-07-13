# Reproduction Risk Register

| ID | Risk | Probability | Impact | Trigger | Mitigation | Owner/status |
|---|---|---|---|---|---|---|
| R-01 | Wrong sign, transpose, or frame in Eqs. (16)–(19) | Medium | Critical | Analytic, rotation, or monotonicity tests fail | Checked local 2020 Eqs. (16)–(34); analytic/rotation/monotonicity/direction-LP tests pass; original-norm residuals independently recomputed | Reproduction lead / MITIGATED FOR PHASE 3; max accepted residual `2.132e-14` |
| R-02 | ANYmal+Kinova results do not transfer numerically to B2+Z1 | High | High | SUF magnitudes differ from paper plots | Accept equation/trend reproduction; label absolute comparisons NOT VERIFIED; add a separate track if original assets arrive | Project lead / ACCEPTED LIMITATION |
| R-03 | Original baseline does not converge | Medium | High | correctly initialized clean-prefix or closed-loop run fails | Single-shot moving Fatrop/Ipopt now succeed; regenerate accepted artifacts and separately test a headless MPC sequence | Baseline lead / PARTIALLY MITIGATED; closed loop OPEN |
| R-04 | Task geometry/controller data are unavailable | High | High | Exact paper trajectory cannot be reconstructed | Use versioned canonical B2+Z1 tasks and publish all parameters; never claim exact hardware reproduction | Experiment lead / ACTIVE |
| R-05 | Problem 3 is poorly scaled or too slow | Medium | High | Ipopt restoration failure, excessive iterations, or memory pressure | Normalize SUF/torque/contact terms, warm-start from Problems 1/2, inspect sparsity and residuals before testing Fatrop | Optimization lead / MITIGATED FOR PHASE 4; 11 iterations, 1.077 s, residual `1.279e-13` |
| R-06 | Quaternion transcription is implemented as Euclidean addition | Medium | Critical | Unit quaternion drift or integration test failure | Centralize Pinocchio `integrate/difference`; forbid direct quaternion subtraction in reproduction modules | Dynamics lead / MITIGATED FOR PHASE 2; max norm error `0` in accepted runs |
| R-07 | Swing/contact indices are inconsistent at switches | Medium | High | Nonzero swing force, duplicated/missing stance constraints | D-014 fixes the control-knot convention; exact swing force/gain unit tests pass; serialize the complete schedule | Contact lead / MITIGATED AT STATIC UNIT LEVEL; multi-phase Phase 5 remains OPEN |
| R-08 | MuJoCo model/controller mismatch dominates robustness results | High | High | Large nominal tracking error or uncommanded slip | Gate disturbed experiments on undisturbed tracking, record model conversion and controller calibration, compare paired seeds only | Simulation lead / DEFERRED TO PHASE 6 |
| R-09 | Direction samples are mislabeled as SUF | Medium | High | Reports use sampled minimum as `rho` | Reserve `SUF` for Problem 2/3 output; direction LP is test-only and explicitly `APPROXIMATION`; simulation metric remains `tested_direction_failure_threshold` | All / POLICY, VERIFIED naming separation in Phase 3 |
| R-10 | Results cannot be traced to code/config | Medium | Critical | Missing manifest, raw data, seed, or solver log | Fail serialization tests and phase acceptance when any required manifest field is absent | Reproduction lead / VERIFIED FOR PHASES 2–3 with hash-checked load, input before/after hashes, raw arrays, curve and solver log; remains active globally |
| R-11 | Dependency changes break baseline | Low | High | clean baseline smoke changes after a lock/update | Separate dependency approval, lock builds, run regression smoke, document rollback | Environment lead / OPEN |
| R-12 | Current staged user work is overwritten | Low | High | unexpected diff in AGENTS.md/PDF/plan | Preserve staged content, review staged and unstaged diffs before every commit | Reproduction lead / ACTIVE |
| R-13 | SO(3) logarithm exact Hessian returns NaN near zero error | Medium | High | Ipopt `Invalid_Number_Detected` in hand-pose tasks | Use documented limited-memory BFGS, retain failure log, and keep independent orientation residual checks | Optimization lead / MITIGATED FOR PHASE 2 |
| R-14 | Hard task constraints remove the posture freedom needed to improve SUF | High | High | NLP1/NLP3 kinematics coincide and independent SUF gain is below 1% | Preserve the negative result; report force-allocation differences; test richer prescribed tasks only in their approved later phases, never loosen Phase 4 constraints after observing data | Optimization lead / OBSERVED IN PHASE 4; independent gain is numerical zero |
| R-15 | Experiment harness diverges from the production entrypoint | Medium | Critical | a harness skips required model/data initialization or produces different parameters | Record initialization contracts, assert positive/expected mass and gravity targets, compare harness construction against `main.py`, invalidate and regenerate affected artifacts | Reproduction lead / TRIGGERED IN PHASE 0; remediation OPEN |

## Escalation rules

- A critical mathematical test failure blocks the corresponding phase.
- A solver return without explicit success is not convergence.
- A phase may be marked `BLOCKED`, but later work requires a report and project
  lead approval; blocking must never be hidden by relaxing tolerances.
- Any new dependency, original-asset substitution, or out-of-scope component
  requires a new decision entry before implementation.
