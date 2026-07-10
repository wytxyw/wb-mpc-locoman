# AGENTS.md

## 1. Project purpose

This repository is used to reproduce and extend:

RoLoMa: Robust Loco-Manipulation for Quadruped Robots with Arms
Ferrolho et al., Autonomous Robots, 2023.

The existing wb-mpc-locoman implementation is the engineering baseline.
The target is not to rewrite the entire repository. The target is to:

1. preserve and reproduce the existing baseline;
2. implement a RoLoMa-style feasible trajectory optimizer, corresponding
   to NLP Problem 1;
3. implement a fixed-trajectory SUF analyzer, corresponding to NLP Problem 2;
4. implement SUF-aware robust trajectory optimization, corresponding
   to NLP Problem 3;
5. reproduce controlled simulation experiments;
6. add one clearly separated research improvement.

The paper PDF in the repository is the primary algorithmic source of truth.

## 2. Source-of-truth hierarchy

When sources disagree, use this priority:

1. mathematical definitions and constraints in the RoLoMa paper;
2. explicit project decisions recorded in docs/reproduction/DECISIONS.md;
3. tested behavior of the current repository;
4. comments and informal assumptions in source code.

Do not silently resolve discrepancies. Record every discrepancy and its
resolution in DECISIONS.md.

## 3. Scope boundaries

### In scope

- Pinocchio/CasADi-based floating-base dynamics;
- Unitree B2 + Z1 or the robot model already supported by the repository;
- prescribed contact schedules;
- inverse-dynamics direct transcription;
- joint, torque, friction and contact constraints;
- end-effector task constraints;
- SUF analysis and optimization;
- simulation-based disturbance experiments;
- reproducible experiment reports.

### Initially out of scope

- real robot deployment;
- perception;
- online object pose estimation;
- automatic contact-sequence discovery;
- reinforcement learning;
- ROS integration unless required by an existing baseline;
- major replacement of the current dynamics stack;
- GUI development.

Do not add an out-of-scope component without documenting the reason and
receiving explicit approval.

## 4. Baseline preservation

- The original baseline behavior must remain runnable.
- Do not modify baseline algorithms merely to simplify the reproduction.
- Prefer adding new modules under `roloma/`, `robustness/`, `tasks/`,
  `experiments/`, and `docs/reproduction/`.
- Refactor shared code only when necessary.
- Every shared-code refactor must have regression tests.
- Never overwrite original experiment configurations.
- Keep baseline and proposed-method configurations separate.

Required comparison groups:

1. existing wb-mpc-locoman baseline;
2. RoLoMa-style NLP Problem 1 without SUF optimization;
3. fixed-trajectory NLP Problem 2 SUF analysis;
4. RoLoMa-style NLP Problem 3 with SUF optimization;
5. any new proposed improvement.

## 5. Development process

For every phase:

1. inspect relevant code and paper sections;
2. update the execution plan before editing;
3. state the implementation hypothesis;
4. identify files to be modified;
5. implement the smallest coherent change;
6. add or update tests;
7. run all relevant commands;
8. inspect numerical residuals;
9. review the git diff;
10. write a phase report.

Do not proceed to the next phase unless the current phase acceptance
criteria are met or the phase is explicitly marked BLOCKED.

## 6. No fabricated success

Never claim that:

- a solver converged unless a solver log confirms it;
- a test passed unless it was executed;
- a result reproduces the paper unless the comparison is documented;
- an experiment was run when only code was generated;
- a numerical value came from the paper when it was inferred;
- hardware behavior was verified using simulation only.

Use these status labels:

- VERIFIED
- PARTIALLY VERIFIED
- NOT VERIFIED
- BLOCKED
- APPROXIMATION

Every approximation must be clearly named and justified.

## 7. Mathematical traceability

Maintain:

`docs/reproduction/PAPER_TRACEABILITY.md`

For every implemented paper component, record:

- paper section;
- equation number;
- mathematical meaning;
- implementation file;
- implementation symbol;
- test file;
- implementation status;
- deviations from the paper.

Do not label a module as RoLoMa-compatible unless it appears in this table.

## 8. Numerical requirements

All optimization results must report:

- solver name and version;
- solver termination status;
- objective value;
- iteration count;
- wall-clock time;
- primal feasibility;
- maximum equality residual;
- maximum inequality violation;
- maximum joint-limit violation;
- maximum torque-limit violation;
- maximum friction-constraint violation;
- end-effector task error;
- random seed;
- configuration file;
- git commit hash.

Do not rely only on visual trajectory playback.

## 9. Reproducibility

- Pin dependency versions.
- Record OS, Python version, CPU/GPU and solver versions.
- All experiments must be launched by scripts or documented commands.
- All plots must be generated from saved raw result files.
- Do not manually edit plotted data.
- Store configuration separately from source code.
- Use deterministic seeds where supported.
- Save solver logs for important experiments.

Each result directory must contain a manifest file.

Suggested format:

```json
{
  "git_commit": "",
  "experiment": "",
  "method": "",
  "config": "",
  "seed": 0,
  "solver": "",
  "solver_status": "",
  "timestamp": "",
  "machine": "",
  "outputs": []
}
```

## 10. Testing rules

At minimum, maintain tests for:

model dimensions and frame names;
generalized-coordinate and tangent-space dimensions;
inverse-dynamics consistency;
integration and dynamics defects;
contact schedule indexing;
stance-foot kinematic constraints;
zero force during swing;
friction constraints;
torque and joint bounds;
SUF static-pose sanity cases;
SUF monotonicity under reduced friction or reduced torque limits;
serialization and result manifests.

For numerical tests, document the tolerance and why it is appropriate.

## 11. Dependency policy
Do not add or upgrade a dependency silently.
Before changing dependencies, document:
reason;
version;
license;
compatibility impact;
rollback procedure.
Prefer existing repository libraries.
Do not replace Pinocchio, CasADi, or the current solver stack without
explicit approval.
## 12. Git policy
Work on a dedicated branch or worktree.
Make one coherent commit per accepted phase.
Do not rewrite unrelated code.
Do not commit generated caches or large binary results.
Before concluding a phase, report:
changed files;
added files;
removed files;
tests run;
unresolved issues.
## 13. Required documentation

Maintain these files:

docs/reproduction/SCOPE.md
docs/reproduction/ARCHITECTURE.md
docs/reproduction/ENVIRONMENT.md
docs/reproduction/PAPER_TRACEABILITY.md
docs/reproduction/DECISIONS.md
docs/reproduction/RISKS.md
docs/reproduction/STATUS.md
docs/reproduction/EXPERIMENT_PROTOCOL.md
docs/reproduction/reports/phase_XX.md

Documentation must be updated in the same change as the corresponding code.

## 14. Definition of done

A phase is done only when:

its code is implemented;
relevant tests pass;
commands and results are recorded;
numerical constraints are inspected;
the phase report is complete;
limitations are explicitly listed;
the diff has been self-reviewed;
the next phase has a clear entry condition.

Code generation alone is not completion.