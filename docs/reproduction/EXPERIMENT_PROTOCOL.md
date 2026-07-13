# Reproduction Experiment Protocol

## Comparison groups

1. original wb-mpc-locoman baseline (four-axis Z1 default preserved);
2. six-axis RoLoMa-style NLP Problem 1;
3. fixed-trajectory Problem 2 analysis of Problem 1;
4. six-axis RoLoMa-style NLP Problem 3;
5. separate minimum-over-time SUF research improvement.

Problem 2 is an analysis result, not a distinct executable trajectory.

## Configuration and seeds

- Every run is launched from a versioned JSON configuration.
- Deterministic optimization uses the configuration seed even when the solver
  itself is deterministic.
- Phase 6 uses paired seeds `0..9` across every executable method.
- A changed parameter produces a new configuration file; original configs are
  never overwritten.

## Required artifacts

Each result directory contains:

```text
manifest.json
config.json
raw_result.npz
residuals.json
solver.log
```

Plots are generated later from `raw_result.npz`; plotted data is never edited
manually.

`manifest.json` must include the git commit, dirty-worktree flag, experiment,
method, configuration path/hash, seed, timestamp, host, solver name/version,
termination status, objective, iterations, wall time, output file hashes, and
all numerical metrics required by AGENTS.md.

## Numerical acceptance

- solver success must be explicit;
- maximum equality residual: `1e-6`;
- maximum inequality, joint, torque, and friction violation: `1e-6`;
- stance-foot position error: `1e-5 m`;
- end-effector position/orientation error: `1e-4 m` / `1e-3 rad`;
- initial/final velocity norm: `1e-6`;
- SUF base-equilibrium and robust-inequality residual: `1e-6`.

Tolerances may not be relaxed without a decision entry and rerunning every
affected comparison.

## Paper-reference experiments

- static/full-stance end-effector task for Problems 1–4;
- wheel/lever-inspired hard end-effector path, labelled APPROXIMATION;
- right-hind-foot lift for contact switching;
- crawl plus manipulation / bucket-inspired task, labelled APPROXIMATION;
- torque/friction reduction analysis for SUF monotonicity.

Phase 2 has two versioned configurations:

- `tasks/configs/problem1_static.json`: one-segment static equilibrium;
- `tasks/configs/problem1_quasistatic_4s.json`: eight equal 0.5 s segments,
  fixed base, full stance, and a smooth knotwise B2+Z1 hand path. This task is
  **APPROXIMATION**, not an original ANYmal+Kinova trajectory.

Problem 1 minimizes the dimensionless time integral of squared torque fractions
and contact-force fractions defined in D-012. The two weights and all equality,
inequality, stance, hand-pose, and boundary-velocity acceptance thresholds are
stored in each schema-v2 JSON config and copied to the result manifest.
Accepted artifacts are generated only by `python -m experiments.problem1` and
are independently revalidated from the saved arrays. They are hash-checked and
replayed with `python -m experiments.problem1_replay --output-dir <result>`.

Phase 3 has matching fixed-input configurations:

- `tasks/configs/problem2_static.json` consumes
  `results/phase_02_revision/static`;
- `tasks/configs/problem2_quasistatic_4s.json` consumes
  `results/phase_02_revision/reach_4s`.

They use unmodified Phase 2 friction/torque capability scales (`1.0`) and
monolithic Ipopt Problem 2. Accepted results are under `results/phase_03/` and
include input NPZ hashes before/after analysis, original-norm SUF residuals,
active constraint rows, and a curve generated from the saved raw result.
Capability scale changes are allowed only for explicitly labelled controlled
sanity experiments; they do not change the trajectory. Finite-direction LPs
are **APPROXIMATION** test oracles and are never saved or named as formal SUF.

Phase 4 has one immutable reference configuration,
`tasks/configs/problem3_quasistatic_4s.json`. Run
`python -m experiments.problem3_compare` to regenerate NLP1, joint NLP3, both
independent fixed-trajectory SUF analyses, a deterministic repeat, and the
complete comparison under `results/phase_04/reach_comparison`. The predefined
primary metric is independent `sum rho` over all eight control knots; no knot
or failed run is filtered. Both methods use the unchanged Phase 2 task and
thresholds. Reference objective weights are `(1,0,0)` for SUF, torque, and
contact-force terms; changing them requires a distinct config and cannot
replace the reference result.

Corrected baseline artifacts are under `results/phase_00/{default_fatrop,
default_ipopt,static_ipopt,default_fatrop_mpc_200}`. They use main-equivalent
initialization, the expected positive mass/gravity target, the clean locked
environment and hash-bearing manifests. Historical `mass=-1.0` artifacts are
preserved only under `results/phase_00/invalid_harness/` and must never enter a
comparison table or plot. Problem 1 artifacts under `results/phase_02*/` remain
independent. Manifests distinguish `wb_mpc_original_baseline` from
`roloma_nlp_problem_1`.

Paper force ranges and timings are contextual references, not B2+Z1
acceptance targets.

## Simulation protocol

MuJoCo disturbed experiments begin only after undisturbed tracking passes:

- joint RMS error `<=0.05 rad`;
- gripper RMS error `<=0.01 m`;
- uncommanded stance slip `<=0.02 m`.

Failure occurs if any condition holds:

- base height below `0.35 m`;
- absolute roll or pitch above `30 deg`;
- stance-foot slip above `0.03 m`;
- gripper error above `0.05 m` for at least `0.25 s`.

Simulation applies declared finite disturbance directions and reports
`tested_direction_failure_threshold`. This metric is not called SUF. Paired
seed comparisons report every seed, median, spread, and number of non-decreasing
pairs; no failed run is silently dropped.

Phase 0 remediation is complete for the optimizer core. Phase 6 may admit the
corrected original baseline group, but it must still pass that phase's
undisturbed physics-tracking gates. The 200-loop headless result is not a
simulation result.

## Reporting labels

Every conclusion uses one of `VERIFIED`, `PARTIALLY VERIFIED`, `NOT VERIFIED`,
`BLOCKED`, or `APPROXIMATION`. Simulation does not verify hardware behavior.
