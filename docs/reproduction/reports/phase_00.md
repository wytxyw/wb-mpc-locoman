# Phase 00 Report — Environment and Original Baseline

Date: 2026-07-10

Status: **PARTIALLY VERIFIED / REOPENED**. Clean installation remains
**VERIFIED**; the original baseline-solver artifacts are invalid as
`main.py`-equivalent evidence because of the initialization error below.

## Post-hoc erratum (2026-07-13)

`experiments.baseline_smoke.build_baseline_ocp` omitted the
`pin.computeAllTerms(...)` call that `main.py` executes before `make_ocp`.
Consequently `OCP.__init__` captured `robot.data.mass[0] == -1.0` instead of
the B2+Z1 mass `77.26826983000421 kg`. The resulting negative gravity-force
target contaminated the objective and initial guess in every Phase 0 solver
artifact.

With the true `main.py` initialization order and otherwise unchanged moving
problem/options, a current-environment diagnostic produced:

| Solver | Status | Iterations | Aggregate violation |
|---|---|---:|---:|
| Fatrop | success / return `0` | 5 | `5.126e-10` |
| Ipopt | `Solve_Succeeded` | 16 | `1.213e-10` |

The historical failures therefore do not establish moving-target
infeasibility. The complete evidence and cross-phase audit are in
`baseline_initialization_erratum.md`. Phase 0 baseline acceptance remains
reopened until the corrected harness is tested in a clean prefix and new
artifacts are saved. No Phase 0 artifact should be used in a method comparison.

## Hypothesis

The original repository can be installed in a clean environment and its
unchanged mathematical formulation can produce at least one successful
headless solve. The default moving-target configuration may remain a recorded
baseline failure; solver configuration changes must be explicit and must not
alter variables, dynamics, constraints, or objective.

## Inputs and source

- parent documentation commit: `b153bc3d658e8a235c100d29f684782c230aed0d`;
- baseline tag: `wb-mpc-original-baseline`;
- original `environment.yaml`, README, `main.py`, `args.py`, and RNEA OCP;
- four-axis `B2_Z1(reference_pose="standing_with_arm_up", arm_joints=4)`.

## Changed and added files

Changed:

- `README.md`: correct `conda env create` command;
- `.gitignore`: separate the `plots` rule from the reproduction comment;
- reproduction environment, decision, and status documents.

Added:

- `environment.lock.yml`;
- `experiments/__init__.py` and `experiments/baseline_smoke.py`;
- `tests/__init__.py` and `tests/test_baseline_smoke.py`;
- this report.

Removed: none. Baseline dynamics/OCP/main algorithms changed: none.

## Environment installation

Attempt 1, conda-forge-only exact lock: **FAILED** during solve because the
working environment's Matplotlib combination required a defaults-channel
`matplotlib-base` build.

Resolution: `D-011` records the already-existing mixed-channel state and the
lock explicitly names `defaults::matplotlib-base=3.11.0`. No package was added
or upgraded relative to the inspected environment.

Attempt 2:

```bash
CONDA_PKGS_DIRS=/tmp/conda-pkgs conda env create \
  --prefix /tmp/wb-mpc-phase0-clean --file environment.lock.yml
```

Result: **VERIFIED**. The environment was created successfully. Python 3.12.13,
Pinocchio 3.3.0, CasADi 3.6.7, NumPy 2.5.1, SciPy 1.18.0, OSQP 0.6.7.post3,
Matplotlib 3.11.0 and MeshCat imported.

## Commands and tests

Current environment and clean environment both ran:

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase0-clean \
  /tmp/wb-mpc-phase0-clean/bin/python \
  -m unittest discover -s tests -v
```

Result: **4 tests passed**, executed in 7.865 s in the clean environment.

Covered behavior:

- exact four-axis dimensions and foot/gripper frames;
- headless construction of the 14-node baseline OCP;
- explicit-success static Ipopt solve;
- manifest, JSON residual/config, NPZ raw data, solver log, and hashes.

## Historical solver results — invalid harness initialization

All runs used the clean environment, seed 0, 14 nodes, and `tau_nodes=3`, but
all were constructed with the invalid `mass=-1.0` value. The numbers are kept
for forensic traceability only.

| Scenario | Solver/config | Status | Objective | Iterations | Wall time | Aggregate violation |
|---|---|---|---:|---:|---:|---:|
| default moving target | Fatrop original | failure / return 1 | 30262.3086 | reported 0 | 4.296 s incl. build | 534.9073 |
| default moving target | Ipopt original, max 100 | `Maximum_Iterations_Exceeded` | 28150.8697 | 100 | 3.537 s incl. build | 433.7675 |
| static stand | Ipopt max 500, tol `1e-6` | `Solve_Succeeded` | 1034.2008 | 121 | 3.890 s incl. build | `2.132e-13` |

Raw artifacts are under ignored `results/phase_00/` with one directory per
row. They are **INVALID_HARNESS evidence** and must not be described as the
behavior of the `main.py` baseline.

## Numerical residual inspection

The baseline exposes only the aggregate Opti constraint vector and bound
violation. A post-hoc row-level inspection located the historical default
maxima in the floating-base RNEA equality's vertical component: `534.907` for
Fatrop and `433.768` for Ipopt. Joint, torque, friction, and task-specific
maxima remain **NOT VERIFIED** because the Phase 0 artifact schema has no
constraint-category registry.

The static aggregate violation `2.132e-13` is numerically small, but no longer
passes the semantic Phase 0 gate because the problem was not initialized like
`main.py`.

## Diff self-review

- `main.py`, `args.py`, `optimization/`, `dynamics/`, `utils/robot.py`, and
  robot models are unchanged.
- The smoke runner calls the same `make_ocp` and baseline classes as `main.py`,
  but the original review missed the required pre-construction
  `computeAllTerms` call. The former equivalence claim is withdrawn.
- The accepted static case changes only Ipopt maximum iterations and tolerance.
- Generated results and caches remain ignored.

## Limitations and unresolved issues

- Correctly initialized single-shot default Fatrop and Ipopt are **VERIFIED**
  in the existing environment, but clean-environment accepted artifacts remain
  **NOT VERIFIED**.
- Full 200-loop `main.py` plus MeshCat playback was not used as an acceptance
  test; the headless runner exercises its optimization core once.
- Baseline residuals cannot yet be split into the categories required for new
  RoLoMa results.
- NVIDIA driver status remains **NOT VERIFIED** and is irrelevant to Phase 0.

## Rollback

Revert the single Phase 0 commit. This removes the lock, smoke runner, tests,
and report and restores the README/ignore rules; baseline algorithms require no
rollback.

## Next entry condition

The clean installation and model-dimension parts of Phase 0 remain accepted.
The baseline-solver part is reopened. Its new entry gate is a corrected
main-equivalent builder, positive-mass/gravity-target regression tests, and
regenerated clean-prefix artifacts. Phase 1--4 do not need rollback because
their independent model adapter computes total mass directly; see the erratum
impact table.
