# SUF extension

This patch adds `whole_body_rnea_suf`, a near-horizon SUF extension of the
whole-body inverse-dynamics MPC.

The implementation follows the original repository structure:

- the optimizer is a subclass next to `ocp_whole_body_rnea.py`;
- model arguments are stored in `DYN_ARGS`;
- `main_suf.py` follows the parameter-at-the-top and `mpc_loop` style of
  `main.py`;
- SUF variables and constraints remain local to each Fatrop stage.

## Install

```bash
python install_overlay.py /path/to/wb-mpc-locoman
cd /path/to/wb-mpc-locoman
python main_suf.py
```

`main_suf.py` runs the baseline and SUF formulations with the same robot,
references, horizon and gait, then reports average, standard deviation, 95th
percentile, maximum solve time, deadline misses and constraint violation.

For generated-C experiments, run one formulation at a time by setting
`compare_baseline = False`, then use the original code-generation workflow.

## Formulation

For each of the first `suf_nodes` stages, the input is extended by:

- `rho`: certified disturbance radius;
- `K_lambda`: scaled affine map from a unit end-effector disturbance to foot
  force increments;
- `slack`: soft minimum-SUF slack.

The floating-base response satisfies

```text
J_support_base.T K_lambda + J_disturbance_base.T rho = 0.
```

The joint response is eliminated analytically. Torque-box and inner
friction-pyramid limits are imposed row by row with squared two-norm
constraints. The implementation does not construct or project a task-space
polytope.

`make_ocp` selects the nominal contact constraint with `friction_model`.
Use `"coulomb"` for the circular Coulomb cone or `"pyramid"` for its regular
inner approximation. `friction_mu` and `friction_sides` configure that shared
model. The SUF formulation requires `"pyramid"`, so its nominal and robust
constraints use exactly the same rows and friction coefficient.

The SUF options are plain model arguments rather than additional runtime
CasADi parameters. This keeps the baseline `OCP` and compiled-solver interface
unchanged. Change the SUF experiment settings at the top of `main_suf.py` and
rebuild the OCP.
