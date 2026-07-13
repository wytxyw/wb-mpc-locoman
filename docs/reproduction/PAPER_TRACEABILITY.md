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
| Sec. 3.2, Eq. (3) | Direct-transcription feasibility problem | Existing OCP is tracking MPC | `roloma.problem1.solve_problem1`; `Problem1Transcription` | `test_problem1_static_solver_reports_success` | VERIFIED for Phase 2 full stance |
| Eq. (4) | Problem 1 decision-variable sequence | RNEA OCP has tangent and adaptive input variables | `Problem1Transcription.q/v/tau/contact_forces`; auxiliary `a` | `test_problem1_variable_shapes` | VERIFIED; explicit auxiliary acceleration is the D-012 algebraic equivalent |
| Sec. 3.3.1, Eq. (5) | Configuration bounds | Existing joint-only bounds | `Problem1Transcription._build_constraints` all state knots | `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED for actuated-joint bounds; quaternion handled on manifold and fixed-base bounds are task-specific |
| Eq. (6) | Velocity bounds | Existing actuated-joint bounds | full generalized-velocity bounds in `_build_constraints` | `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED at every state knot; task config supplies six base limits |
| Eq. (7) | Torque bounds | Existing bounds only for `tau_nodes` | full-control-horizon bounds in `_build_constraints` | `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED |
| Sec. 3.3.2 | Initial/final zero velocity | Existing MPC tracks nonzero velocity and does not impose final zero | `_build_constraints`; `validate_result` | `test_stance_hand_and_boundary_constraints` | VERIFIED; accepted maxima `2.031e-35` static and `7.862e-18` quasi-static |
| Sec. 3.3.3, Eq. (8) | Hard hand/foot forward-kinematics poses | Existing arm velocity and foot zero-velocity constraints | `_build_constraints`; `RoLoMaModel.end_effector_orientation_error` | `test_stance_hand_and_boundary_constraints`, `test_end_effector_orientation_error`, `test_nontrivial_hard_pose_trajectory_converges` | VERIFIED for full stance and configured hand poses; one-segment duplicate rows are eliminated per D-013 and independently checked |
| Sec. 3.3.4 | Zero contact force in swing | Multiplicative constraint in `OCP.setup_constraints` | inactive-contact equality in `Problem1Transcription._build_constraints` | `test_swing_contact_force_is_zero` | VERIFIED for a three-stance-foot unit solve; multi-phase switching schedule remains Phase 5 |
| Sec. 3.3.5, Eq. (9) | First tangential friction-pyramid bound | Existing quadratic cone | `roloma.constraints.friction_pyramid`; applied in `_build_constraints` | `test_inside_boundary_and_outside_points`, `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED in accepted trajectories |
| Eq. (10) | Second tangential friction-pyramid bound | Existing quadratic cone | same symbols as Eq. (9) | same tests as Eq. (9) | VERIFIED in accepted trajectories |
| Eq. (11) | Positive normal contact force | Existing nonnegative normal force | fifth row of `friction_pyramid`, applied at every active contact/control | friction unit and Problem 1 residual tests | VERIFIED APPROXIMATION: strict inequality closed numerically |
| Sec. 3.3.6, Eq. (12) | Inverse-dynamics torque | RNEA available | full-horizon `model.inverse_dynamics` equality in `_build_constraints` | `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED; accepted max residual `1.421e-13` |
| Eq. (13) | Semi-implicit dynamics defects | Existing code propagates configuration with `v_k` | `v[k+1]=v[k]+h*a[k]`; manifold `integrate(q[k],h*v[k+1])` | `test_semi_implicit_rnea_and_bounds_residuals` | VERIFIED; accepted configuration/velocity defects `2.220e-16` / `6.939e-18` |
| Sec. 3.4.1 | NLP Problem 1 | No paper-equivalent builder | `roloma.problem1.solve_problem1`; `validate_result`; `load_problem1_artifacts` | `Problem1StaticTest`, `Problem1QuasistaticTest` | VERIFIED for repeatable, replayable static and 4 s B2+Z1 APPROXIMATION tasks; absolute paper trajectory NOT VERIFIED |
| Sec. 3.4.2, Eq. (14) | Problem 2 variables `rho,K_lambda` | No baseline equivalent | `robustness.suf_problem2.analyze_suf`, `_solve_core`; fixed `TrajectoryResult` input | `test_shapes_solver_and_paper_residuals`, `test_fixed_trajectory_is_not_modified` | VERIFIED for `[N]` and `[N,12,3]`; 2020 scaled-response meaning recorded in D-014 |
| Eq. (15) | `rho >= 0` | None | `add_suf_node_constraints`; `validate_suf_result` | `test_shapes_solver_and_paper_residuals` | VERIFIED; accepted violation `0` |
| Eq. (16) | Robust friction inequality | None | exact squared SOC in `add_suf_node_constraints`; original norm in `validate_suf_result` | `test_analytic_matrix_fixture_has_unit_suf`, `test_lower_friction_does_not_increase_controlled_static_suf`, direction LP cross-check | VERIFIED; accepted original-norm violation `0` |
| Eq. (17) | Reconstruct `K_tau` | None | `reconstruct_k_tau` | analytic fixture, rotation invariance, residual test | VERIFIED for `[N,18,3]`; accepted reconstruction residual `0` |
| Eq. (18) | Floating-base SUF equality | None | `add_suf_node_constraints`; `validate_suf_result` | `test_shapes_solver_and_paper_residuals`, analytic fixture | VERIFIED; accepted max `2.132e-14` |
| Eq. (19) | Robust actuator-torque inequality | None | exact squared SOC in `add_suf_node_constraints`; original norm in `validate_suf_result` | `test_lower_torque_limit_does_not_increase_controlled_static_suf`, direction LP cross-check | VERIFIED; accepted original-norm violation `0` |
| Eq. (20) | Maximize sum of fixed-trajectory SUF | None | `analyze_suf` monolithic/node modes | `test_node_and_monolithic_solutions_match` | VERIFIED; eight-knot max difference `6.671e-11 N` |
| Sec. 3.4.3, Eq. (21) | Combined Problem 3 variables | None | `roloma.problem3.Problem3Transcription`; shared `add_suf_node_constraints` | `test_joint_variables_solver_and_shared_residuals`, `test_fixed_trajectory_reduces_exactly_to_problem2`, `test_zero_suf_weight_is_problem1_consistent` | VERIFIED implementation: 1,169 variables = 873 Problem 1 + `8*(1+36)`; no duplicated robust equations |
| Eq. (22) | Maximize sum of trajectory SUF | None | `Problem3Transcription._build_objective`; reference weights `(1,0,0)` | `test_objective_contributions_and_artifacts`, `Problem3QuasistaticComparisonTest` | VERIFIED objective and independent cross-check; Phase 4 experiment PARTIALLY VERIFIED because the predefined 1% gain was `1.58e-14%` |
| Sec. 3.5 | Prescribed contact switching; zero swing `K_lambda` | Periodic gait flags and swing-force constraint exist | inactive block equality in shared `add_suf_node_constraints` | `test_swing_contact_k_lambda_block_is_zero` | VERIFIED at static unit level with exact zero block; multi-phase switching remains NOT VERIFIED until Phase 5 |

## Computation and experiments

| Paper item | Paper evidence | Repository status | Planned evidence |
|---|---|---|---|
| Sec. 3.6 / Table 1 | Problem 1/2/3 solve times at 50/100 Hz | Eight-knot B2+Z1 NLP1/NLP3 solves VERIFIED at `0.641/1.077 s`; paper timing remains NOT VERIFIED | Report B2+Z1 timings beside, never as a direct reproduction claim |
| Table 2 | Variable/constraint/Jacobian sizes for 4 s at 100 Hz | Eight-knot B2+Z1 NLP3 size VERIFIED: `1,169/2,131/41,099`; paper 100 Hz size NOT VERIFIED | Saved in manifest/report |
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
