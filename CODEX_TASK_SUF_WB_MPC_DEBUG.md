# Codex/work task: audit, debug, and improve SUF-enabled whole-body inverse-dynamics MPC

## 0. Operating instructions

Work directly in the current local checkout. The repository is an experimental research codebase, not a production software project.

Before editing:

1. Run `git status --short` and `git diff`.
2. Read the current versions of:
   - `main.py`
   - `main_suf.py`
   - `args.py`
   - `utils/gait_sequence.py`
   - `optimization/ocp.py`
   - `optimization/ocp_whole_body_rnea.py`
   - `optimization/ocp_whole_body_rnea_suf.py`
   - `optimization/ocp_factory.py`
   - the relevant files in `dynamics/`
   - the Fatrop/code-generation files in `codegen/`
3. Do not assume that an earlier overlay, task description, or variable layout is still correct. Derive the current layout from the local code.
4. Preserve existing user changes. Do not reset, replace, or reformat unrelated files.
5. Diagnose before redesigning. The first deliverable is a written account of the current mathematical program and the actual root causes found in code.

---

# 1. Mandatory code-style contract

The patch must look as though it belongs in the upstream repository.

## 1.1 User-facing experiment script

`main_suf.py` must retain the style of upstream `main.py`:

- experiment parameters are explicit variables near the top of the file;
- use a direct `main()` and a small `mpc_loop()`;
- use simple `print()` statements and NumPy lists/arrays for results;
- use the existing `make_ocp`, `DYN_ARGS`, `SOLVER_ARGS`, robot, gait, and solver interfaces;
- keep the control flow readable from top to bottom;
- a researcher should be able to edit gait, nodes, weights, and solver settings in one place;
- add only a few focused plotting/statistics helpers when they materially improve the experiment.

Do **not** introduce:

- `argparse`, Hydra, YAML experiment frameworks, dataclass configuration trees, Pydantic, or a plugin system;
- a custom logging framework;
- generic benchmark classes, callback frameworks, registries, result databases, or production telemetry;
- broad command-line validation or defensive exception layers;
- a large test harness for a small research experiment.

A small optional `main_suf_debug.py` is acceptable only when it is shorter and clearer than overloading `main_suf.py`. Prefer a boolean such as `debug_suf = True` and a few direct diagnostics in `main_suf.py`.

## 1.2 OCP implementation

The SUF optimizer must follow the style of `OCPWholeBodyRNEA`:

- subclass the existing RNEA OCP;
- reuse `super()` where the nominal state, objective, dynamics, solution retraction, and code generation already work;
- append only the required local stage variables;
- keep stage-local getters such as `get_rho(i)` and `get_K_lambda(i)` explicit;
- keep the mathematical constraints close to the code that creates them;
- preserve the current state/input interleaving and stage-wise Fatrop sparsity;
- avoid adding cross-stage dense variables or constraints unless mathematically necessary;
- avoid symbolic SVD, symbolic pseudoinverse, or symbolic null-space bases in the main NLP;
- add concise comments for non-obvious equations, not tutorials or long prose blocks.

Do **not** introduce:

- a generic robust-optimization framework;
- abstract constraint-builder hierarchies;
- duplicated copies of the baseline OCP;
- a new configuration layer solely for SUF;
- wrappers around every CasADi operation;
- extensive runtime type checking or engineering boilerplate.

A small pure-numeric helper in the existing module is acceptable for warm-start projection or diagnostics. Create a separate helper file only when the same logic is genuinely reused and the resulting code is simpler.

## 1.3 Patch discipline

- Keep the number of changed files small.
- Do not reformat upstream code globally.
- Every new parameter must have one clear experimental purpose.
- Do not add fallback behavior that silently changes the physical SUF metric.
- Mathematical approximations must be selectable and named explicitly, for example `suf_response_bound = "soc_squared"` or `"box_inner"`.
- Keep the baseline `whole_body_rnea` behavior unchanged.
- C code generation must remain compatible.

---

# 2. Observed results that must be explained

The current implementation produced the following results under otherwise identical settings.

## Walk

```text
Avg solve time (ms): 132.9940
Std solve time (ms): 7.9187
95th percentile (ms): 147.2492
Max solve time (ms): 156.1834
Deadline misses: 1.0
Avg CV (inf norm): 3016835.8627
Avg SUF (N): 39.8470
Min SUF (N): -103.4866
```

## Trot

```text
Avg solve time (ms): 100.6327
Std solve time (ms): 34.7947
95th percentile (ms): 138.8598
Max solve time (ms): 168.1231
Deadline misses: 1.0
Avg CV (inf norm): 1.152861
Avg SUF (N): 1.62409e-05
Min SUF (N): -7.50038e-09
```

## Stand

```text
Avg solve time (ms): 139.9651
Std solve time (ms): 6.8553
95th percentile (ms): 150.2848
Max solve time (ms): 157.8481
Deadline misses: 1.0
Avg CV (inf norm): 441405.3154
Avg SUF (N): 35.7024
Min SUF (N): -144.8854
```

Treat these as evidence, not valid SUF measurements.

Required preliminary interpretation:

1. Walk and stand have enormous constraint violations. Their positive average SUF and large negative minima are values extracted from infeasible/nonconverged candidates and are not physically meaningful.
2. Trot is numerically much closer to the expected structural result: the radius is approximately zero and the negative minimum is consistent with floating-point tolerance. However, `CV ≈ 1.15` is still too large for the candidate to be called feasible. Determine which constraint group causes it.
3. The lower average solve time for trot does not by itself indicate a better solution. It may reflect an earlier failure mode, a lower-dimensional active-contact geometry, a structurally zero radius, or different iteration behavior.
4. Do not compute average/minimum SUF over all solver outputs. Compute SUF statistics only over accepted feasible candidates.

---

# 3. Intended mathematical model

At node `k`, nominal inverse dynamics are

\[
M(q_k)a_k+b(q_k,v_k)
= S^\top\tau_k+J_{s,k}^\top\lambda_k+J_{a,k}^\top f_{a,k}.
\]

An additional disturbance force `d_k` acts at a selected disturbance frame with Jacobian `J_d`. Under the original instantaneous SUF definition, the planned acceleration remains unchanged:

\[
S^\top\Delta\tau_k+J_{s,k}^\top\Delta\lambda_k+J_{d,k}^\top d_k=0.
\]

Use affine recourse

\[
\Delta\tau_k=K_{\tau,k}d_k,\qquad
\Delta\lambda_k=K_{\lambda,k}d_k,
\]

and scaled variables

\[
\bar K_{\tau,k}=\rho_kK_{\tau,k},\qquad
\bar K_{\lambda,k}=\rho_kK_{\lambda,k}
\]

for `||d_k||_2 <= rho_k`.

Partition the transposed Jacobians into floating-base and actuated-joint rows:

\[
J_s^\top=
\begin{bmatrix}J_{s,b}^\top\\J_{s,j}^\top\end{bmatrix},\qquad
J_d^\top=
\begin{bmatrix}J_{d,b}^\top\\J_{d,j}^\top\end{bmatrix}.
\]

With active contact mask

\[
C_k=\operatorname{blkdiag}(c_{1,k}I_3,\ldots,c_{4,k}I_3),
\]

use

\[
\bar K_{\lambda,k}^{\mathrm{active}}
=C_k\bar K_{\lambda,k}.
\]

The base equality is

\[
J_{s,b,k}^\top\bar K_{\lambda,k}^{\mathrm{active}}
+J_{d,b,k}^\top\rho_k=0.
\]

Eliminate the joint torque response:

\[
\bar K_{\tau,k}
=-J_{s,j,k}^\top\bar K_{\lambda,k}^{\mathrm{active}}
-J_{d,j,k}^\top\rho_k.
\]

For symmetric joint torque limits, impose both sides:

\[
\|\bar K_{\tau,k}[j,:]\|_2
\le \tau_{j,\max}-\tau_{j,k}-m_{\tau,j},
\]

\[
\|\bar K_{\tau,k}[j,:]\|_2
\le \tau_{j,\max}+\tau_{j,k}-m_{\tau,j}.
\]

For each row `a_r^T lambda <= b_r` of an inner friction-pyramid approximation:

\[
\|a_r^\top\bar K_{\lambda,k}^{\mathrm{active}}\|_2
\le b_r-a_r^\top\lambda_k-m_{\lambda,r}.
\]

Always impose

\[
\rho_k\ge0.
\]

An optional soft threshold may be used:

\[
\rho_k+s_k\ge\rho_{\min},\qquad s_k\ge0.
\]

The stage objective may add

\[
-w_\rho\rho_k+w_ss_k^2,
\]

using documented normalization.

Do not change this physical metric while debugging. Directional SUF or acceleration-accommodation metrics must be separate modes with separate names and reports.

---

# 4. First isolate formulation bugs from warm-start bugs

Perform the checks in this order.

## 4.1 Baseline regression

Run unmodified `whole_body_rnea` for stand, walk, and trot with warm start both disabled and enabled. Record feasibility and timing. Confirm that the SUF patch did not change the baseline.

## 4.2 Zero-radius embedding test

This is mandatory and should be implemented as a compact diagnostic.

For a baseline feasible trajectory, evaluate the SUF problem at

\[
\rho_k=0,\qquad \bar K_{\lambda,k}=0,
\]

with `suf_torque_margin = 0` and `suf_friction_margin = 0`.

At zero radius, the SUF extension should reduce to the nominal problem. Therefore:

- the SUF base equality is exactly satisfied;
- robust torque constraints reduce to nominal torque bounds;
- robust friction constraints reduce to nominal friction-pyramid feasibility;
- the candidate must not acquire a large additional violation.

If the baseline feasible trajectory is not feasible after inserting zero SUF variables, there is a formulation, variable-layout, sign, indexing, or nominal-cone mismatch. Do not work on warm start until this is fixed.

## 4.3 Single-node fixed-state SUF subproblem

At one feasible nominal node, freeze `q`, `v`, `a`, `lambda`, and `tau`. Solve only for `rho` and `K_lambda`.

Test:

1. `rho = 0`, `K = 0` feasibility;
2. a fixed small positive `rho` feasibility;
3. maximizing `rho`;
4. stand, walk, and trot contact modes.

This isolates the SUF model from the trajectory NLP and Fatrop horizon coupling.

## 4.4 No-warm-start SUF OCP

Run the full SUF OCP with warm start disabled. If walk/stand still show enormous violations, the main defect is not contact-switch warm start.

---

# 5. Audit the actual variable and constraint layout

For every node, print once at construction time:

- `nu_opt[i]`;
- offsets and lengths of acceleration, force, torque, `rho`, `K_lambda`, and slack;
- whether `i < tau_nodes` and `i < suf_nodes`;
- the dimensions returned by `get_a`, `get_forces`, `get_tau`, `get_rho`, and `get_K_lambda`.

Verify all of the following in the actual code:

1. Appending SUF variables does not cause the inherited `get_tau(i)` to include `rho`, `K`, or slack.
2. For `i >= tau_nodes`, robust torque constraints use the joint part of RNEA, not an empty or SUF-contaminated torque slice.
3. `nf` includes arm force when present, but `K_lambda` and friction constraints cover only foot contact forces.
4. The disturbance Jacobian is the intended frame and contains the intended translational rows in the correct frame convention.
5. The support Jacobian block order matches the force vector and `gait_sequence.py` foot order.
6. The base/joint row partition uses the first six generalized-force rows and the remaining actuated rows.
7. The sign convention in the SUF equality is consistent with the RNEA force convention.
8. `rho >= 0` is part of the NLP for every SUF node in interpreted and compiled paths.
9. Retraction and statistics use the same offsets as the optimization model.
10. The code-generated solver uses the same `opti.x` layout as the Python extractor.

Add one concise layout assertion or debug print path. Do not add a generic schema/validation system.

---

# 6. Constraint-group diagnostics

The current single `CV (inf norm)` is insufficient. Add a small diagnostic path that reports the maximum violation of each group:

- state integration;
- RNEA base equality;
- RNEA joint equality;
- joint position/velocity bounds;
- torque bounds;
- stance velocity;
- swing velocity;
- swing force zero;
- nominal friction cone;
- SUF base equality;
- `rho >= 0`;
- SUF torque upper-side constraints;
- SUF torque lower-side constraints;
- SUF friction constraints;
- SUF minimum-radius/slack constraints.

Prefer recording each constraint slice when it is created. A small list of `(name, start, stop)` ranges is acceptable. Do not build a generic constraint-management framework.

For every candidate, print detailed group diagnostics only when:

- the solve is infeasible;
- the solve time is above a threshold;
- a contact switch occurs in an SUF node;
- or `debug_suf` is enabled.

This must identify the source of `CV = 3e6`, `4e5`, and `1.15`.

---

# 7. Structural SUF diagnostic for each gait

Define

\[
H_k=J_{s,b,k}^\top C_k,\qquad E_k=J_{d,b,k}^\top.
\]

A positive isotropic fixed-acceleration SUF requires

\[
\operatorname{range}(E_k)\subseteq\operatorname{range}(H_k).
\]

Compute with a numeric SVD outside the CasADi NLP:

\[
r_{\mathrm{range},k}
=\|(I-H_kH_k^\dagger)E_k\|_F.
\]

Report per SUF node:

- contact bitmask and active-contact count;
- singular values and numerical rank of `H_k`;
- `range_residual`;
- accepted `rho`;
- SUF base-equality residual;
- minimum nominal torque margin;
- minimum nominal friction-pyramid margin.

Expected hypothesis to test:

- trot with two point contacts may have structural isotropic SUF equal to zero;
- stand and walk should not be interpreted until their infeasibility is fixed;
- a near-zero trot result with small range incompatibility diagnostics is a model property, not an objective-weight problem.

Do not remove the base equality to force a positive result.

---

# 8. Contact-aware warm start

The upstream warm start already replaces contact forces using the new contact schedule, but it may reuse old state increments, acceleration, and torque. This can make the initial guess inconsistent with the shifted horizon and the new contact mode.

Implement the smallest clear correction that diagnostics justify.

## 8.1 Store only the last accepted feasible solution

Store previous trajectory, inputs, contact schedule, knot times, initial state, and SUF variables only after a candidate passes the acceptance test.

A failed candidate must not:

- overwrite `DX_prev` or `U_prev`;
- overwrite the previous accepted contact schedule;
- become the next warm start;
- advance the simulated MPC state;
- enter accepted SUF statistics.

## 8.2 Time-align and rebase state increments

Preferred method:

1. Recover previous absolute states with the previous initial state.
2. Shift query times by the applied control interval.
3. Interpolate configuration on the Pinocchio manifold and velocity linearly.
4. Rebase every interpolated state against the new `x_init` using the repository state-difference function.
5. Set the first state increment exactly to zero.

A corrected compact version of the repository's interpolation warm start is preferred over a new trajectory class.

## 8.3 Contact transition rules for force warm start

Classify each foot/node as:

- stance to stance;
- stance to swing;
- swing to stance;
- swing to swing.

Use:

- current swing: force exactly zero;
- stance to stance: interpolate previous force, then project into the friction cone/pyramid interior;
- swing to stance: initialize from the repository load-distribution target or a small local projection;
- arm force: initialize from the current command.

## 8.4 Recompute torque from the selected warm variables

After choosing warm `q`, `v`, `a`, and forces, compute

\[
\tau_k^0=
[\operatorname{RNEA}(q_k^0,v_k^0,a_k^0,F_{c,k}^0)]_{\mathrm{joint}}.
\]

Do not retain an old torque after changing contact forces. Clip only for initialization, and report the base RNEA residual before clipping.

If base RNEA residual dominates, optionally add a tiny node-local numeric least-squares projection of acceleration/contact force. Keep it outside the main OCP and keep the implementation compact.

## 8.5 SUF-variable warm start

For unchanged mode, reuse previous SUF variables only if the new SUF base-equality residual is below a threshold.

For any changed mode or large residual, use

\[
\rho_k^0=0,\qquad
\bar K_{\lambda,k}^0=0,\qquad
s_k^0=\max(\rho_{\min},0).
\]

Mask all swing-foot rows of the recourse map.

## 8.6 Dual warm start

Confirm which solver path actually passes multipliers. Clear dual warm starts after a contact-mode change or failed solve in paths that use them. Do not add dual handling to the compiled path unless the current interface supports it cleanly.

---

# 9. Candidate acceptance and fallback

Define a direct acceptance rule in `main_suf.py`, with experiment parameters near the top:

```python
feasibility_tol = 1e-5
rho_tol = 1e-7
```

Accept a candidate only if:

- all values are finite;
- solver status indicates success when available;
- total constraint violation is below `feasibility_tol`;
- every extracted SUF radius is at least `-rho_tol`.

For accepted candidates, report `max(rho, 0)` to remove only tiny numerical noise.

For rejected candidates:

- increment a failure counter;
- print constraint-group diagnostics;
- retain the last feasible warm start;
- do not advance the state with the failed candidate;
- optionally use the last feasible first control as the experiment fallback.

Do not hide failures by clipping a materially negative radius or reporting raw solver iterates as solutions.

---

# 10. Numerical conditioning

Inspect the current representation of

\[
\|r\|_2\le m.
\]

If implemented as

\[
r^\top r\le m^2,\qquad m\ge0,
\]

note that the constraint gradient vanishes at `r = 0`, `m = 0`. This may be relevant for trot when the true SUF is zero.

Implement a selectable conservative comparison mode:

\[
|r_j|\le m/\sqrt{m_d}.
\]

This is an inner approximation of the 2-norm constraint and avoids the zero-gradient quadratic degeneracy. Keep the existing squared form for comparison. Do not silently replace one with the other.

Normalize the SUF objective and variables using explicit scales, for example:

- radius scale around `100 N`;
- contact response scale around robot weight;
- torque response scale using joint torque limits.

Report the exact scaling used.

---

# 11. Experiment program and matrix

Keep `main_suf.py` in the upstream experimental style. Add top-level switches such as:

```python
compare_baseline = True
debug_suf = False
warm_start_mode = "contact_aware"  # "off", "original", "contact_aware"
suf_response_bound = "soc_squared"  # or "box_inner"
```

Avoid a command-line framework.

Run at minimum:

- gait: stand, walk, trot;
- warm start: off, original, contact-aware;
- SUF nodes: 1 and 2;
- interpreted Fatrop first, then generated C Fatrop;
- zero arm force and one nonzero task-relevant force;
- squared and conservative box response constraints.

Report:

- mean, median, standard deviation, p95, p99, max;
- deadline-miss ratio;
- solver-return ratio and accepted-feasible ratio;
- initial and final constraint violation;
- constraint-group maximum violations;
- switch and nonswitch timing distributions;
- accepted per-node SUF only;
- range/rank diagnostics;
- minimum torque and friction margins;
- iterations/evaluations where available;
- overhead relative to baseline.

Store simple NumPy arrays and optionally make a small Matplotlib figure. Do not add pandas or a result-management package unless already used by the repository.

---

# 12. Required debugging sequence

Execute in this order and document each result:

1. Baseline RNEA, warm start off.
2. Baseline RNEA, original warm start.
3. SUF model with `rho` and `K` fixed to zero.
4. Single-node fixed-state SUF subproblem.
5. Full SUF OCP, warm start off.
6. Full SUF OCP, original warm start.
7. Full SUF OCP, contact-aware warm start.
8. Stand/walk/trot structural range test.
9. Compare squared and box response constraints.
10. Generate C code only after interpreted results are feasible and consistent.

Do not optimize runtime before the model passes steps 1 through 6.

---

# 13. Acceptance criteria

The patch is acceptable only if:

1. The baseline OCP is unchanged and still runs.
2. A baseline feasible solution embedded with `rho = K = 0` remains feasible in the SUF model with zero extra margins.
3. Every accepted sample has total constraint violation below the selected tolerance.
4. No accepted sample has `rho < -1e-7`.
5. Failed candidates never contaminate state propagation, stored trajectories, or warm starts.
6. Constraint-group diagnostics explain the previously observed walk, trot, and stand violations.
7. State increments are time-aligned and rebased when contact-aware warm start is selected.
8. Swing forces and swing recourse rows are zero.
9. Newly active contact forces are initialized consistently.
10. Warm torque is recomputed from the selected warm state, acceleration, and forces.
11. Switch and nonswitch timing are reported separately.
12. Trot near-zero SUF is interpreted using the support-wrench range test.
13. The stage-wise variable ordering and Fatrop sparsity are preserved.
14. C code generation still works after interpreted-mode correctness is established.
15. `main_suf.py` and the SUF OCP remain concise and stylistically consistent with the upstream research code.

---

# 14. Deliverables

1. A small git patch.
2. A concise `SUF_DEBUG_REPORT.md` containing:
   - the actual current SUF formulation and variable layout;
   - root causes found;
   - constraint-group evidence;
   - the zero-radius embedding test;
   - stand/walk/trot structural diagnostics;
   - before/after feasibility and timing;
   - remaining limitations.
3. A readable `main_suf.py` following the upstream `main.py` experiment style.
4. Optional focused numeric tests for layout extraction, friction projection, and range diagnostics. Do not create a large testing framework.
5. A final summary listing changed files and the reason for each change.

Run syntax checks and all locally available experiments. State clearly what could not be run because of unavailable hardware, dependencies, or code-generation toolchains.
