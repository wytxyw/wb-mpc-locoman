# Phase 01 Report — Model, Dynamics, and Contact Units

Date: 2026-07-10

Status: **VERIFIED**.

## Implementation hypothesis

The repository's six-axis B2 + Z1 model and existing Pinocchio/CasADi RNEA
force convention can support the paper formulation if configuration updates
remain on the Pinocchio manifold and if foot/end-effector force signs are
verified independently against Jacobian-transpose identities. The paper's
four-sided friction pyramid is implemented as a separate generator rather than
altering the baseline quadratic cone.

## Mathematical basis

- Sec. 3.1 / Eq. (1): floating-base state, with the accepted quaternion
  deviation and a 24-dimensional tangent space;
- Eq. (2): `M(q)a+h(q,v)=S^T tau+J_s(q)^T lambda+J_e(q)^T f`;
- Eqs. (9)–(10): four-sided inner approximation with `mu/sqrt(2)`;
- Eq. (11): closed numerical approximation `f_n >= 0`.

All Jacobians use `LOCAL_WORLD_ALIGNED`, their first three rows are linear, and
positive forces act from the environment on the robot.

## Changed and added files

Added:

- `roloma/__init__.py`, `roloma/model.py`, `roloma/constraints.py`;
- `tasks/__init__.py`, `tasks/spec.py`;
- `tests/test_model_dynamics.py`, `tests/test_contact_constraints.py`;
- this report.

Changed:

- `PAPER_TRACEABILITY.md` and `STATUS.md`.

Removed: none. Baseline files changed: none.

## Implemented units

- full six-axis model contract and actuation selection matrix;
- CasADi configuration `integrate/difference`, mass, nonlinear effects,
  support/hand Jacobians, frame poses, nominal RNEA, and disturbed RNEA;
- numeric wrappers used by independent tests;
- direct contact basis, single/stacked four-sided friction pyramids, and bound
  violation helpers;
- immutable contact schedules, end-effector pose targets, and task/time-grid
  specifications.

## Tests and commands

```bash
MPLCONFIGDIR=/tmp/matplotlib-phase1 \
  /tmp/wb-mpc-phase0-clean/bin/python \
  -m unittest discover -s tests -v
```

Result: **14 tests passed** in 8.849 s, including the four Phase 0 regression
tests and ten Phase 1 tests.

The first Jacobian test used a forward difference and measured `2.512e-8`,
above the unchanged `1e-8` gate. It was replaced by a central difference on the
same configuration manifold; no tolerance was relaxed.

## Numerical inspection

| Check | Maximum error | Gate | Status |
|---|---:|---:|---|
| integrate/difference round trip | `1.096e-16` | `1e-10` | VERIFIED |
| quaternion norm after integration | exactly `1.0` at print precision | unit norm | VERIFIED |
| RNEA vs `M a+h-J_s^T lambda` | `4.263e-14` | `1e-8` | VERIFIED |
| foot force sign identity | below `1e-8` | `1e-8` | VERIFIED |
| end-effector disturbance sign identity | below `1e-8` | `1e-8` | VERIFIED |
| foot Jacobian vs central difference | `5.154e-11` | `1e-8` | VERIFIED |

Model facts: `nq=25`, `nv=24`, `nj=18`, point-foot force dimension 12,
total model mass `77.2682698300042 kg`, and expected FR/FL/RR/RL plus
`gripperCenter` frames.

Friction tests accepted interior and boundary points, rejected excess tangent
and negative normal force, checked direct orthonormal bases, and verified the
four-contact stacked matrix shape `(20,12)`.

## Diff self-review

- no modification to `utils/robot.py`, `dynamics/`, `optimization/`, or
  `main.py`;
- the model adapter reuses existing RNEA but verifies it against an independent
  numeric Pinocchio/Jacobian calculation;
- nominal reproduction RNEA accepts only 12 foot-force values; the separate
  disturbed function makes the 3D hand disturbance explicit;
- task arrays are copied and made read-only to prevent silent schedule changes;
- the baseline quadratic cone remains untouched.

## Risks and limitations

- The strict paper inequality `f_n>0` remains the documented closed
  approximation `f_n>=0`.
- The verified helpers are not yet assembled into an optimization problem, so
  Problems 1–3 remain **NOT IMPLEMENTED**.
- Base-velocity bounds and task-specific limits must be supplied by Phase 2
  configurations; the free-flyer URDF bounds are not physically meaningful.
- Contact impacts are outside this phase.

## Post-hoc Phase 0 impact audit (2026-07-13)

Phase 1 is not affected by the Phase 0 smoke-runner mass error.
`RoLoMaModel.__init__` calls `pin.computeTotalMass` directly and recorded
`77.2682698300042 kg`; it does not read a Phase 0 artifact. The four historical
Phase 0 regression tests included in the 14-test count still executed and
passed, but their static solver test no longer proves equivalence to `main.py`.
The ten Phase 1 model/contact checks and their numerical residuals remain
valid.

## Rollback

Revert the Phase 1 commit. All new code is isolated under `roloma/`, `tasks/`,
and tests, so baseline behavior requires no rollback.

## Next entry condition

The six-axis dimensions, manifold, dynamics, Jacobians, force signs, contact
matrix, task types, and regression suite meet Phase 1 gates. Phase 2 may build
NLP Problem 1 from these verified units.
