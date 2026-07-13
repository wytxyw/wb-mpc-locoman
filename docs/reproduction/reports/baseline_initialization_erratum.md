# Baseline Initialization Erratum and Cross-Phase Impact Audit

Date: 2026-07-13

Status: **VERIFIED DIAGNOSIS AND REMEDIATION**. Corrected Phase 0 evidence now
passes; the Phase 1--4 RoLoMa implementations were **NOT AFFECTED** by the
erroneous historical mass value.

## Finding

The Phase 0 headless builder did not reproduce the initialization order in
`main.py`. `OCP.__init__` reads `robot.data.mass[0]`, but that Pinocchio data
entry is still the sentinel `-1.0` until an algorithm that populates composite
body masses has run. `main.py` calls `pin.computeAllTerms(...)` before
`make_ocp`; `experiments.baseline_smoke.build_baseline_ocp` did not.

Observed on the four-axis B2+Z1 model:

| Quantity | Before `computeAllTerms` | After `computeAllTerms` |
|---|---:|---:|
| `robot.data.mass[0]` | `-1.0` | `77.26826983000421 kg` |
| front-foot vertical target | `-3.924 N` | `303.20069081 N` |
| rear-foot vertical target | `-5.886 N` | `454.80103622 N` |

At the initial trot phase, FL and RR are stance feet. With the initialized
mass, their targets sum to `758.00172703 N`, equal to robot weight at the
precision shown. With the sentinel mass, both forces point downwards and the
objective/warm start pull away from floating-base equilibrium.

The saved Phase 0 failure solutions were re-evaluated row by row. Their largest
violations are the vertical component of
`OCPWholeBodyRNEA.setup_dynamics_constraints`' floating-base RNEA equality at
multiple nodes:

| Historical artifact | Aggregate violation | Located constraint |
|---|---:|---|
| default Fatrop | `534.9072726870621` | base RNEA, vertical component |
| default Ipopt | `433.7675259729984` | base RNEA, vertical component |

They are not evidence that joint limits or the requested hand velocity make
the moving problem infeasible.

## Correct-initialization diagnostic

The baseline files are unchanged between the Phase 0 commit and current commit
`051282b`: `git diff 4d5da89..051282b -- main.py args.py optimization dynamics
utils/robot.py experiments/baseline_smoke.py` is empty. A current-environment
single-shot diagnostic repeated the original moving target and solver options,
adding only the `main.py` initialization call before OCP construction:

| Solver | Original options | Status | Iterations | Aggregate violation |
|---|---|---|---:|---:|
| Fatrop | `max_iter=10`, `tol=1e-3` | success / return `0` | 5 | `5.126139512867667e-10` |
| Ipopt | `max_iter=100`, `tol=1e-3` | `Solve_Succeeded` | 16 | `1.212505651437823e-10` |

This diagnostic established the repair before implementation. The same
construction was subsequently run in a recreated clean prefix and saved with
manifests; results are recorded below.

The Fatrop failure log with the sentinel mass executed iterations 0--9, entered
restoration and repeatedly reported `degenerate Jacobian`. Its saved
`iterations_count=0` is an incomplete CasADi/Fatrop statistic, not evidence
that Fatrop performed no iterations. With the sentinel mass and 500 Ipopt
iterations, aggregate violation falls to `6.957470597512838e-4`, but the solver
still reports `Maximum_Iterations_Exceeded`; increasing the budget is therefore
not the correct repair.

## Secondary baseline weaknesses

These issues amplify sensitivity but do not explain the corrected run's
success or invalidate the isolated RoLoMa implementation:

- first-solve `u_des` assigns force targets to every foot before a previous
  solution exists to zero swing-foot forces;
- schedule constraints are multiplied by `in_contact` or `1-in_contact`,
  leaving constant zero rows. The moving problem has 192 zero-Jacobian rows
  out of 1,773; the static problem has 168;
- the moving problem combines a two-foot trot, swing-foot velocity equalities,
  a hard hand-velocity equality and a nonconvex squared friction cone, so it is
  more sensitive to an invalid force target than the static problem.

These are separate baseline-quality issues. Removing or reformulating them
would modify the baseline algorithm and requires its own decision and
regression evidence.

## Cross-phase impact audit

| Scope | Dependency on faulty Phase 0 value/artifact | Impact | Required action |
|---|---|---|---|
| Phase 0 clean installation | none | none | retain installation evidence |
| Historical Phase 0 solver artifacts | constructed with `mass=-1.0` | **INVALID AS MAIN-EQUIVALENT BASELINE EVIDENCE** | retained under `invalid_harness/` only |
| Corrected Phase 0 artifacts | main-equivalent initialization and positive mass | none | accepted for optimizer comparisons |
| Phase 1 model/dynamics/contact units | `RoLoMaModel` calls `pin.computeTotalMass` directly | none | no rerun required for this erratum |
| Phase 2 Problem 1 | uses `RoLoMaModel.mass` for `m*g/4`; does not load Phase 0 artifacts | none | no rerun required |
| Phase 3 Problem 2 | consumes Phase 2 trajectory and the same positive model mass | none | no rerun required |
| Phase 4 Problem 3 | composes Phase 2/3 and uses the same positive model mass | none | no rerun required |
| Phase 5 contact switching | planned on the RoLoMa adapter | no current impact | retain positive-mass contract test |
| Phase 6 baseline comparison | consumes corrected Phase 0 baseline evidence | Phase 0 blocker cleared | still requires Phase 6 physics-tracking gate |

The full regression suite includes the historical static baseline test. Its
pass result remains a fact, but that test no longer establishes equivalence to
`main.py`; it did not assert a positive mass or correct gravity-force target.
The Phase 1--4 acceptance tests remain meaningful because their model and data
paths are separate.

## Verification performed after the audit

The current six-axis adapter was instantiated independently and compared with
a fresh Pinocchio total-mass computation:

```text
adapter_mass = 77.2682698300042
independent_total_mass = 77.2682698300042
```

The complete current test suite then ran in the existing `wb-mpc` environment:

```bash
MPLCONFIGDIR=/tmp/matplotlib-baseline-erratum \
  /home/asuka/anaconda3/envs/wb-mpc/bin/python \
  -m unittest discover -s tests -q
```

That pre-repair audit result was **42 tests passed in 28.328 s**. After the
repair, the recreated clean prefix passed the expanded **44-test** suite,
including mass/gravity-target and three-loop MPC regression tests.

## Remediation implementation and results

The minimum baseline-preserving correction was completed:

1. `build_baseline_ocp` now executes the same `pin.computeAllTerms(model, data,
   q0, zeros(nv))` call as `main.py`, before `make_ocp`;
2. regressions assert `ocp.mass > 0`, equality with
   `pin.computeTotalMass(model)`, and that active trot force targets sum to
   `m*g`;
3. manifests record the initialization method, mass and node-zero active/swing
   force-target diagnostic;
4. `/tmp/wb-mpc-phase0-clean` was recreated from `environment.lock.yml`, and
   three corrected single-solve result directories were regenerated;
5. historical directories were moved to `results/phase_00/invalid_harness/`;
6. a 200-loop headless Fatrop MPC optimizer sequence completed 200/200 solves
   with maximum aggregate violation `3.360896982940176e-6`.

Here `f_des` is the unmasked nominal input-cost target, so its swing-foot
entries may be nonzero. They are not solved contact forces; the baseline masks
the warm start and imposes swing zero-force constraints separately.

Corrected single-solve results are Fatrop 5 iterations / `5.126e-10`, Ipopt 16
/ `1.213e-10`, and static Ipopt 62 / `1.990e-13`. The 200-loop sequence used
728 total iterations and had mean aggregate violation `1.961e-7`; exact
load-dependent wall times are retained in its manifest and raw arrays.

A more robust long-term change would replace `self.data.mass[0]` in the shared
baseline OCP constructor with `pin.computeTotalMass`. That touches every
baseline dynamics formulation and is therefore a shared-code refactor, not the
minimum harness correction. It requires explicit approval and regression tests
for all OCP variants.

The remediation changes only the experiment harness and its tests. It does not
change `main.py`, `optimization/`, `dynamics/`, robot assets, solver numerical
options, or baseline equations.
