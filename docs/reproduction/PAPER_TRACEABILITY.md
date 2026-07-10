# Paper-to-Code Traceability

Primary source: Ferrolho et al., *RoLoMa: Robust Loco-Manipulation for
Quadruped Robots with Arms*, Autonomous Robots 47 (2023), 1463–1481.

No component may be labelled RoLoMa-compatible until this table identifies an
implementation symbol and a passing test symbol.

## Equations and constraints

| Paper | Mathematical meaning | Existing baseline evidence | Planned implementation | Planned test | Status / deviation |
|---|---|---|---|---|---|
| Sec. 3.1, Eq. (1) | Floating-base configuration and generalized velocity | `utils.robot.Robot`; free-flyer Pinocchio model | `roloma.model.RoLoMaModel` | `test_six_axis_dimensions_and_frames`, `test_manifold_round_trip` | VERIFIED with documented quaternion deviation (`nq=25,nv=24`) from MRP (`nq=nv=24`) |
| Eq. (2) | `M a+h=S^T tau+Js^T lambda+Je^T f` | `DynamicsWholeBodyTorque.rnea_dynamics` | `RoLoMaModel.inverse_dynamics`, support/end-effector Jacobians | `test_rnea_matches_matrix_identity_and_force_sign`, `test_end_effector_disturbance_sign` | VERIFIED at unit level; max inspected residual `4.263e-14` |
| Sec. 3.2, Eq. (3) | Direct-transcription feasibility problem | Existing OCP is tracking MPC | `solve_problem1` | `test_problem1_static` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (4) | Problem 1 decision-variable sequence | RNEA OCP has tangent and adaptive input variables | `Problem1Transcription` | `test_problem1_variable_shapes` | NOT VERIFIED; explicit auxiliary acceleration will be documented |
| Sec. 3.3.1, Eq. (5) | Configuration bounds | Existing joint-only bounds | shared bound constraints | `test_joint_bounds_all_knots` | PARTIALLY VERIFIED; no paper-compatible full trajectory |
| Eq. (6) | Velocity bounds | Existing actuated-joint bounds | shared bound constraints | `test_velocity_bounds_all_knots` | PARTIALLY VERIFIED |
| Eq. (7) | Torque bounds | Existing bounds only for `tau_nodes` | full-horizon torque bounds | `test_torque_bounds_all_controls` | NOT VERIFIED / REQUIRED GAP |
| Sec. 3.3.2 | Initial/final zero velocity | Existing MPC tracks nonzero velocity and does not impose final zero | task boundary constraints | `test_zero_boundary_velocity` | NOT VERIFIED / NOT IMPLEMENTED |
| Sec. 3.3.3, Eq. (8) | Hard hand/foot forward-kinematics poses | Existing arm velocity and foot zero-velocity constraints | task-pose and stance-target constraints | `test_stance_position`, `test_hand_pose` | NOT VERIFIED / REQUIRED GAP |
| Sec. 3.3.4 | Zero contact force in swing | Multiplicative constraint in `OCP.setup_constraints` | explicit schedule-indexed equality | `test_swing_force_zero` | PARTIALLY VERIFIED; indexing tests absent |
| Sec. 3.3.5, Eq. (9) | First tangential friction-pyramid bound | Existing quadratic cone | `roloma.constraints.friction_pyramid` | `test_inside_boundary_and_outside_points` | VERIFIED generator; not yet applied to a trajectory NLP |
| Eq. (10) | Second tangential friction-pyramid bound | Existing quadratic cone | `roloma.constraints.friction_pyramid` | `test_inside_boundary_and_outside_points` | VERIFIED generator; not yet applied to a trajectory NLP |
| Eq. (11) | Positive normal contact force | Existing nonnegative normal force | fifth row of `friction_pyramid` | `test_inside_boundary_and_outside_points` | VERIFIED APPROXIMATION: strict inequality closed numerically |
| Sec. 3.3.6, Eq. (12) | Inverse-dynamics torque | RNEA available | Problem 1 RNEA constraint | `test_problem1_rnea_residual` | PARTIALLY VERIFIED |
| Eq. (13) | Semi-implicit dynamics defects | Existing code propagates configuration with `v_k` | manifold `integrate(q_k,h v_{k+1})` and torque defect | `test_semi_implicit_defects` | NOT VERIFIED / REQUIRED GAP |
| Sec. 3.4.1 | NLP Problem 1 | No paper-equivalent builder | `roloma.problem1.solve_problem1` | Problem 1 test suite | NOT VERIFIED / NOT IMPLEMENTED |
| Sec. 3.4.2, Eq. (14) | Problem 2 variables `rho,K_lambda` | No matching symbols found | `robustness.suf_problem2` | `test_suf_variable_shapes` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (15) | `rho >= 0` | None | SUF scalar bound | `test_suf_nonnegative` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (16) | Robust friction inequality | None | matrix-level robust counterpart | analytic and monotonicity tests | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (17) | Reconstruct `K_tau` | None | `reconstruct_k_tau` | `test_k_tau_equilibrium` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (18) | Floating-base SUF equality | None | SUF base equilibrium | `test_suf_base_residual` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (19) | Robust actuator-torque inequality | None | matrix-level torque counterpart | analytic/limit-reduction tests | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (20) | Maximize sum of fixed-trajectory SUF | None | `analyze_suf` | `test_node_vs_monolithic_suf` | NOT VERIFIED / NOT IMPLEMENTED |
| Sec. 3.4.3, Eq. (21) | Combined Problem 3 variables | None | `roloma.problem3.solve_problem3` | `test_problem3_shapes` | NOT VERIFIED / NOT IMPLEMENTED |
| Eq. (22) | Maximize sum of trajectory SUF | None | exact reference Problem 3 objective | independent Problem 2 comparison | NOT VERIFIED / NOT IMPLEMENTED |
| Sec. 3.5 | Prescribed contact switching; zero swing `K_lambda` | Periodic gait flags and swing-force constraint exist | phase-target contact schedule | switching index/zero-block tests | NOT VERIFIED; baseline does not fix stance positions or contain SUF |

## Computation and experiments

| Paper item | Paper evidence | Repository status | Planned evidence |
|---|---|---|---|
| Sec. 3.6 / Table 1 | Problem 1/2/3 solve times at 50/100 Hz | NOT VERIFIED; different hardware, robot, solver and software | Report B2+Z1 timings beside, never as a direct reproduction claim |
| Table 2 | Variable/constraint/Jacobian sizes for 4 s at 100 Hz | NOT VERIFIED | Save exact CasADi sizes and sparsity for every benchmark |
| Sec. 4.2 | 30-minute real-robot repeatability | OUT OF SCOPE | No hardware claim |
| Sec. 4.3 | Wheel +24%, lever +18% mean SUF | NOT VERIFIED | Versioned B2+Z1 hard-path tasks; test relative trend only |
| Sec. 4.4 | Leg capability/SUF analysis | NOT VERIFIED | Torque/friction reduction monotonicity and active-constraint diagnostics |
| Sec. 4.5 | SUF falls when right-hind contact breaks | NOT VERIFIED | 2 s, 50 Hz prescribed foot-lift benchmark |
| Sec. 4.6 | Bucket trials 1.1–5.1 kg | NOT VERIFIED; hardware/object assets unavailable | Bucket-inspired simulation labelled APPROXIMATION |
| Sec. 5 | Contact-location optimization | Not selected as Phase 7 improvement | OUT OF CURRENT SCOPE unless separately approved |
| Sec. 6.3 | Whole-body robustness analysis | Future-work reference only | Not selected for Phase 7 |

## SUF naming guard

The baseline `arm_force_des`, contact-force regularization, friction slack,
torque slack, and finite direction samples do not satisfy Eqs. (14)–(20) and
must not appear in this table as SUF implementations.
