# Reproduction Decisions

## D-001 — Baseline isolation

- **Decision:** preserve the original wb-mpc-locoman algorithms and defaults;
  add reproduction code in separate modules and configurations.
- **Reason:** baseline behavior is a required comparison group.
- **Status:** ACCEPTED.

## D-002 — Reproduction robot

- **Decision:** use the full six-axis B2 + Z1 model for Problems 1–3; retain
  the current four-axis model for the original baseline.
- **Reason:** the six-axis configuration has 18 actuated joints, matching the
  paper's model dimension while using repository-native assets.
- **Deviation:** B2 + Z1 is not the paper's ANYmal + Kinova.
- **Status:** ACCEPTED.

## D-003 — Configuration representation

- **Decision:** retain Pinocchio's quaternion free flyer and use manifold
  `integrate/difference` operations.
- **Reason:** changing the repository dynamics stack to MRP would add risk and
  violate the preferred-stack policy.
- **Deviation:** paper Eq. (1) uses three MRP orientation coordinates; this
  implementation has `nq=25`, `nv=24`.
- **Status:** ACCEPTED.

## D-004 — SUF definition

- **Decision:** SUF is implemented only through paper Eqs. (14)–(20), using
  `rho`, `K_lambda`, the base equilibrium equality, and friction/torque robust
  inequalities.
- **Reason:** end-effector force tracking, nominal force margins, and sampled
  directions are different quantities.
- **Status:** ACCEPTED.

## D-005 — Nominal end-effector force

- **Decision:** the nominal Problem 1 end-effector disturbance is zero. The
  nominal `lambda` contains only four point-foot forces.
- **Reason:** paper Eq. (2) states the unexpected end-effector force is zero in
  nominal circumstances.
- **Status:** ACCEPTED.

## D-006 — Reference solver

- **Decision:** use Ipopt as the correctness/reference backend and treat
  Fatrop as a performance backend after numerical acceptance.
- **Reason:** the current Fatrop default probe does not report success, and
  the paper used Knitro, which is not in the repository.
- **Status:** ACCEPTED.

## D-007 — Reproduction criterion

- **Decision:** primary acceptance is equation-level and qualitative-trend
  reproduction on B2 + Z1. Paper absolute force and timing values are
  reference-only.
- **Reason:** original task, trajectory, robot, and controller assets are not
  available.
- **Status:** ACCEPTED AS DEFAULT; may be extended if original assets arrive.

## D-008 — Contact model

- **Decision:** use the paper's four-sided inner friction pyramid and
  nonnegative normal force. Strict `f_n > 0` is represented by the closed
  numerical constraint `f_n >= 0`.
- **Reason:** strict inequalities are not representable in standard NLP
  bounds.
- **Status:** APPROXIMATION, explicitly tested and reported.

## D-009 — Simulation backend

- **Decision:** use MuJoCo 3.10.0 in Phase 6 after explicit dependency
  approval; finite-direction simulation outputs are not called SUF.
- **Status:** PLANNED, dependency not yet added.

## D-010 — Research improvement

- **Decision:** Phase 7 maximizes the minimum `rho` over time using a
  two-stage lexicographic solve, separate from reference Problem 3.
- **Status:** PLANNED.

## D-011 — Phase 0 conda channel lock

- **Decision:** reproduce the observed environment with explicit `conda-forge`
  and `defaults` channels and a channel-qualified `defaults::matplotlib-base`.
- **Reason:** a conda-forge-only exact lock was unsatisfiable on 2026-07-10;
  the existing working environment already contains this mixed-channel build.
- **Compatibility impact:** no package is added or upgraded relative to the
  inspected environment; the previously implicit channel is made explicit.
- **Rollback:** remove `environment.lock.yml` and continue using the original,
  less reproducible `environment.yaml`.
- **Status:** ACCEPTED FOR PHASE 0.
