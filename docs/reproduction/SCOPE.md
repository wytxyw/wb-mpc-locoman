# RoLoMa Reproduction Scope

## Goal

Reproduce the mathematical formulation and qualitative robustness trends of
Ferrolho et al. (2023) on the B2 + six-axis Z1 model supported by this
repository, while preserving the original wb-mpc-locoman baseline.

The project has five required comparison groups:

1. the original wb-mpc-locoman baseline;
2. RoLoMa-style NLP Problem 1;
3. fixed-trajectory NLP Problem 2 / SUF analysis;
4. RoLoMa-style NLP Problem 3;
5. the separately labelled minimum-over-time SUF research improvement.

## Reproduction level

- **Primary acceptance target:** mathematical and qualitative-trend
  reproduction on B2 + Z1.
- **NOT VERIFIED:** reproduction of the paper's absolute force values,
  trajectories, or solve times. The paper used ANYmal + Kinova, MRP base
  coordinates, RigidBodyDynamics.jl and Knitro, and its task assets are not in
  this repository.
- If the original robot model, controller parameters, tasks, and trajectories
  become available, they will be added as a separate numerical-reproduction
  track. They will not replace the B2 + Z1 track.

## In scope

- Pinocchio/CasADi floating-base dynamics and manifold integration;
- prescribed point-foot contact sequences and stance locations;
- inverse-dynamics direct transcription;
- joint, velocity, torque, friction, and end-effector task constraints;
- paper-equivalent NLP Problems 1, 2, and 3;
- SUF computation using `rho`, `K_lambda`, and reconstructed `K_tau`;
- prescribed contact switching;
- saved raw results, manifests, solver logs, residual reports, and plots;
- controlled MuJoCo disturbance experiments after dependency approval;
- a separately named minimum-over-time SUF research improvement.

## Out of scope

- real-robot deployment or hardware claims;
- perception, online object-pose estimation, or Vicon integration;
- automatic contact-sequence discovery or complementarity contact planning;
- reinforcement learning;
- ROS integration or GUI development;
- replacement of Pinocchio, CasADi, or the existing solver stack;
- treating end-effector force tracking, a force margin, or direction sampling
  as the paper's SUF.

## Fidelity rules

- The paper PDF is the primary algorithmic source.
- The repository uses a quaternion free flyer (`nq=25`, `nv=24`) instead of
  the paper's MRP coordinates. Pinocchio `integrate` and `difference` are used
  on the configuration manifold; this is a documented implementation
  deviation, not an equation change in tangent space.
- The nominal contact vector `lambda` contains only four point-foot forces.
  The end-effector force in the paper is the unknown disturbance and is zero
  in nominal Problem 1 dynamics.
- Finite disturbance directions may validate simulation behavior, but their
  minimum is reported as a tested-direction failure threshold, never as SUF.

## Completion boundary

A phase is complete only after its tests, solver status, classified residuals,
raw outputs, manifest, diff review, and phase report meet the acceptance gate.
Code generation alone is not completion.
