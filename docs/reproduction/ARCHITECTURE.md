# Reproduction Architecture

## Existing baseline

`main.py` constructs `B2_Z1(arm_joints=4)`, selects an OCP through
`optimization.make_ocp`, and repeatedly solves a short-horizon tracking MPC.

The baseline has an initialization-order contract: `main.py` calls
`pin.computeAllTerms(model, data, q0, zeros(nv))` before constructing the OCP,
because the current OCP constructor reads `data.mass[0]`. The original Phase 0
smoke builder skipped this step and captured the sentinel `-1.0`; those solver
artifacts are invalid as entrypoint-equivalent evidence. The corrected harness
now preserves this order, records the mass/initialization method in manifests,
and tests the positive mass and active-contact gravity target.

The baseline layers are:

1. `utils/robot.py`: URDF/SRDF loading, reduced robot construction, limits,
   and frame identifiers;
2. `utils/gait_sequence.py`: periodic trot/walk/stand contact flags and swing
   phase;
3. `dynamics/`: Pinocchio/CasADi centroidal, acceleration, RNEA, and ABA
   functions;
4. `optimization/`: CasADi Opti formulations and Fatrop, Ipopt, or custom
   OSQP-SQP interfaces;
5. `main.py`: hard-coded targets, MPC loop, optional plotting, and MeshCat
   playback.

The baseline is preserved. RoLoMa modules are not registered in the existing
OCP factory unless a later phase explicitly demonstrates that doing so is
necessary and regression-tested.

## Confirmed baseline differences from the paper

- geometric time steps instead of an equal fixed step;
- tangent increments relative to the current MPC initial state instead of a
  standalone offline trajectory artifact;
- explicit-Euler configuration propagation in the current RNEA OCP instead of
  paper-style semi-implicit Euler;
- torque bounds only for `tau_nodes` (default 3), not the whole horizon;
- quadratic friction cones rather than four-sided inner pyramids;
- stance-foot zero velocity rather than fixed stance-foot position;
- velocity and end-effector force tracking rather than hard task poses and
  zero initial/final velocity;
- no `rho`, `K_lambda`, `K_tau`, or SUF constraints.

## Proposed modules

```text
tasks/spec.py
    immutable task/contact/bound specifications
          |
roloma/model.py ---- roloma/constraints.py
          |                  |
roloma/problem1.py -- robustness/suf_problem2.py
          \                  /
             roloma/problem3.py
                      |
        research/min_suf.py (separate method)
                      |
       experiments + result serialization
                      |
       simulation/mujoco_backend.py (Phase 6)
```

## Public data contracts

`TaskSpec` contains the equal time grid, initial state, contact activity,
stance targets, end-effector pose constraints, friction coefficients, model
bounds, optional fixed-base task flag, and seed. Phase 2 JSON files are loaded
by `tasks.problem1.load_problem1_config` and do not alter baseline settings.

`TrajectoryResult` contains:

- `time: [M]`;
- `q: [M,nq]`, `v: [M,nv]`;
- `a: [N,nv]`, `tau: [N,nj]`;
- `lambda: [N,4,3]`;
- `contact_active: [N,4]` and `foot_targets: [N,4,3]`;
- solver metadata and a classified `ResidualReport`.

The Python field for paper `lambda` is `contact_forces` (with a `lambda_`
property because `lambda` is a Python keyword); NPZ artifacts use the exact key
`lambda`.

`SufResult` contains:

- `rho: [N]`;
- `K_lambda: [N,12,3]` with zero rows for swing contacts;
- `K_tau: [N,nj,3]` reconstructed without matrix inversion;
- active-constraint diagnostics, solver metadata, and residuals.

`RobustTrajectoryResult` composes an unchanged `TrajectoryResult`, a joint
`SufResult`, and raw/weighted `Problem3ObjectiveContributions`. Problem 3 does
not define a second dynamics or robustness implementation: it instantiates
`Problem1Transcription` and appends the same public
`add_suf_node_constraints` builder used by fixed-trajectory Problem 2.

The stable callable interfaces are:

```python
solve_problem1(model, task, options) -> TrajectoryResult
analyze_suf(model, trajectory, task, options) -> SufResult
solve_problem3(model, task, problem1_options, problem3_options)
    -> RobustTrajectoryResult
validate_result(model, task, result) -> ResidualReport
```

## Data and solver flow

1. Load the full six-axis B2 + Z1 model (`nq=25`, `nv=24`, `nj=18`).
2. Validate task dimensions and generate contact/friction matrices.
3. Build an Ipopt reference NLP with CasADi Opti; Fatrop is a later
   performance backend, not the correctness oracle.
4. Save raw arrays to NPZ and metadata/configuration to JSON.
5. Recompute residuals independently from saved arrays.
6. Generate plots only from saved artifacts.

Unlike the baseline OCP constructor, `RoLoMaModel` obtains mass with
`pin.computeTotalMass(model, data)` during construction. Problems 1--3 use
only this adapter and their own artifacts; they neither inherit the Phase 0
sentinel value nor consume a Phase 0 trajectory. This isolation is the basis
for retaining their acceptance after the Phase 0 erratum.

`roloma.problem1.load_problem1_artifacts` verifies all manifest hashes before
reconstructing `TrajectoryResult`. `python -m experiments.problem1_replay`
then checks the saved schedule against `config.json`, recomputes all residuals,
and either performs a headless knot replay or optional MeshCat visualization.

Phase 2 uses `roloma.transcription.Problem1Transcription`: direct configuration
variables plus an explicit auxiliary acceleration, semi-implicit manifold
integration, full-horizon inverse dynamics/bounds/friction, and hard pose
constraints. `roloma.transcription.validate_result` recomputes every reported
residual from output arrays rather than trusting the Opti constraint vector.
Objective weights and acceptance thresholds are immutable `Problem1Options`
members populated from each schema-v2 task JSON and copied into the manifest.

Phase 3 uses `robustness.suf_problem2.analyze_suf`. It consumes a hash-checked
Phase 2 artifact and treats `q/v/a/tau/lambda/contact_active/time` as immutable
data. At each of the `N` control knots it optimizes only `rho` and the scaled
`K_lambda[12,3]`, reconstructs `K_tau[18,3]`, and independently checks the
original-norm robust counterparts. `tasks.problem2` loads capability/solver
settings without rewriting the Phase 2 config. `experiments.problem2` hashes
the input before and after analysis and generates `suf_curve.png` only from the
saved Problem 2 NPZ.

Phase 4 uses `roloma.problem3.Problem3Transcription`. It retains every Problem
1 variable and constraint, appends `rho[1,N]` and flattened
`K_lambda[36,N]`, and replaces only the objective. Reference weights implement
paper Eq. (22); optional torque/contact regularizers reuse the exact Problem 1
expressions and remain explicit in JSON. `experiments.problem3_compare`
regenerates NLP1, both independent Problem 2 analyses, NLP3, a deterministic
NLP3 repeat, objective contributions, raw arrays, plots, and manifests in one
command.

## Coordinate and sign conventions

- Spatial Jacobians use `LOCAL_WORLD_ALIGNED`; the first three rows are linear
  velocity in the inertial frame.
- The first six tangent coordinates are the unactuated floating base and the
  remaining coordinates are actuated joints.
- Positive foot forces act from the environment on the robot.
- RNEA is checked against `M(q)a + h(q,v) - J_s(q)^T lambda`.
- Phase 3 SUF disturbances are expressed in the inertial frame because the
  translational hand and support Jacobians are both `LOCAL_WORLD_ALIGNED`. A
  rotated orthonormal disturbance coordinate basis produces the same `rho`, as
  verified by the response-rotation test.
- `K_lambda` and `K_tau` are the scaled boundary response matrices from the
  2020 derivation: for `f=rho*chi`, the adjustments are `K_* chi`. They are not
  nominal forces and are not unscaled feedback gains; see D-014.
