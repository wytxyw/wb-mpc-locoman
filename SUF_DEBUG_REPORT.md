# SUF whole-body MPC debug report

## Current mathematical program and layout

The nominal model uses the repository RNEA convention

\[
\tau_{rnea}(q,v,a,\lambda,f_a)
=M(q)a+b(q,v)-J_s(q)^T\lambda-J_a(q)^Tf_a.
\]

The first six entries are constrained to zero. For `i < tau_nodes`, the
remaining entries equal the optimized joint torque and that torque is bounded.
The SUF extension keeps the acceleration fixed and appends, at each
`i < suf_nodes`, `rho`, the column-major `12 x 3` scaled foot-force response
`K_lambda`, and one soft-minimum slack. It does not include the arm force in
`K_lambda`.

For the B2-Z1 configuration used here, `ndx_opt = 44`, `na_opt = 22`,
`nf = 15`, and `nj = 16`. With `tau_nodes = 3` and `suf_nodes = 2`, the input
sizes are `[91, 91, 53, 37, ..., 37]`. Within an SUF input the slices are:

- acceleration `[0:22]`;
- all nominal forces `[22:37]` (12 foot plus 3 arm);
- torque `[37:53]`;
- radius `[53:54]`;
- scaled foot response `[54:90]`;
- slack `[90:91]`.

The inherited torque getter is explicitly limited to `[37:53]`, so appended
SUF variables cannot contaminate torque extraction. State and input variables
remain interleaved by stage, including in the generated solver.

The implemented SUF equality is

\[
J_{s,b}^T C\bar K_\lambda + J_{d,b}^T\rho=0,
\qquad
\bar K_\tau=-J_{s,j}^TC\bar K_\lambda-J_{d,j}^T\rho.
\]

Both torque sides and every row of the same inner friction pyramid used by the
nominal OCP are robustified. `rho >= 0`, slack nonnegativity, and the optional
soft minimum are explicit constraints. `soc_squared` retains the exact
`sumsqr(response) <= margin**2` representation. `box_inner` instead uses
`abs(response_l) <= margin/sqrt(3)`, a named conservative inner approximation.
The objective uses a 100 N radius/slack scale and a robot-weight contact
response scale (758.002 N in these experiments).

## Root causes

1. The reported walk and stand radii were taken from failed Fatrop candidates.
   They are not SUF measurements. The MPC loop previously retracted every
   returned vector, advanced the state, overwrote the warm start, and included
   every raw radius in the statistics without a solver-status or feasibility
   acceptance test.
2. The original `fatrop.max_iter = 10` is insufficient for this extension.
   More importantly, the squared response constraint has zero gradient at
   zero response and zero margin. Trot is structurally forced to zero radius,
   so it repeatedly encounters exactly this degeneracy. Increasing the limit
   to 50 did not make this representation reliable.
3. The large violation is not caused by a sign, force order, or stacked-layout
   bug. At 50 iterations, failed squared-mode walk was dominated by SUF
   friction (`2.17e5`) and robust torque (`3.05e4`); failed trot was dominated
   by RNEA base equality (`326`) and swing force (`195`). Earlier 10-iteration
   candidates similarly failed in swing force and RNEA. The SUF base equality
   itself was small in those candidates.
4. The original warm start reuses state increments relative to an old initial
   state and retains acceleration/torque after replacing contact forces. This
   does not cause the no-warm-start formulation failure, but it makes initial
   candidates inconsistent. The contact-aware path now time-shifts absolute
   states, interpolates configuration on the Pinocchio manifold, rebases them,
   applies contact transition rules, projects retained stance forces into the
   pyramid interior, corrects base acceleration locally, and recomputes torque.

The support and disturbance Jacobians both use `LOCAL_WORLD_ALIGNED`
translational rows. Their foot order is `FR, FL, RR, RL`, identical to the
force vector and gait schedule. The first six generalized-force rows are the
floating base, and the RNEA sign gives the equality above.

## Required isolation tests

All values below were measured locally with CasADi 3.6.7, Pinocchio 3.3.0, and
Fatrop from the `wb-mpc` Conda environment.

### Baseline and zero-radius embedding

The baseline remained feasible with warm start off and original warm start.
Representative two-loop final violations were below `1.3e-11` for all three
gaits. Mean solve times in milliseconds were:

| gait | warm off | original warm |
| --- | ---: | ---: |
| stand | 68.3 | 66.4 |
| walk | 72.1 | 68.9 |
| trot | 71.0 | 64.0 |

A feasible baseline stacked solution was inserted into the SUF layout with
`rho = 0`, `K_lambda = 0`, zero margins, and zero soft minimum. Total violation
was unchanged: `4.26e-11` (stand), `2.46e-7` (walk), and `6.59e-6` (trot).
Every added SUF constraint group had exactly zero extra violation.

### Fixed-state single-node problem

At node zero of each feasible baseline solution, the numeric `box_inner` LP
gave:

| gait | zero radius feasible | 1 N feasible | maximum radius (N) |
| --- | --- | --- | ---: |
| stand | yes | yes | 31.167 |
| walk | yes | yes | 30.601 |
| trot | yes | no | 0 |

This isolates the local SUF equations from trajectory integration and Fatrop
horizon coupling.

### Structural range test

At the nominal initial configuration, both SUF nodes have the same initial
contact mode:

| gait | mask | singular values of `H` | rank | range residual |
| --- | --- | --- | ---: | ---: |
| stand | 1111 | 2.268, 2.254, 2.000, 0.760, 0.579, 0.340 | 6 | 1.57e-15 |
| walk | 1011 | 1.973, 1.958, 1.732, 0.619, 0.497, 0.228 | 6 | 1.63e-14 |
| trot | 0110 | 1.610, 1.589, 1.414, 0.538, 0.473, 1.36e-16 | 5 | 0.804 |

Thus the arm disturbance wrench is outside the two-point trot support range.
Positive isotropic fixed-acceleration SUF is impossible for this trot mode.
Removing the base equality would change the metric and is not appropriate.

## Full OCP results

With no warm start, 50 iterations, `box_inner`, zero arm force, and two SUF
nodes, all candidates passed the `1e-5` acceptance threshold:

| gait | time (ms) | final CV | accepted radii (N) |
| --- | ---: | ---: | --- |
| stand | 193.7 | 4.27e-13 | 31.169, 27.275 |
| walk | 247.4 | 2.42e-13 | 30.602, 27.102 |
| trot | 270.0 | 9.93e-9 | 0, 0 |

The tiny negative raw trot radius was within `rho_tol` and is reported as zero
only after acceptance. For one and two SUF nodes, zero and `[10, 0, 0]` N arm
forces, all 12 gait/configuration cases were accepted. The nonzero arm force
gave first-node radii 32.852 N (stand), 32.289 N (walk), and 0 N (trot).

For comparison, `soc_squared` at 50 iterations returned solver failure for all
three initial solves: stand CV `2.04e-6`, walk CV `2.17e5`, and trot CV `326`.
These candidates are rejected and contribute no SUF statistics.

A 16-loop walk comparison with `box_inner` accepted every candidate. Mean solve
times were 224.8 ms (off), 152.9 ms (original), and 212.5 ms (contact-aware).
After adding the node-local base-acceleration correction, the contact-aware
second-loop initial CV dropped from roughly 129 in the first diagnostic version
to 0.963, and its base RNEA warm residual dropped to `1.4e-13`. This correction
targets consistency, not a guaranteed timing improvement. Short stand and trot
tests for all three warm modes also had 100% acceptance.

All measured solve times exceed the illustrative 12.5 ms deadline on this
machine. Runtime optimization was intentionally deferred until feasibility was
established.

## Acceptance, diagnostics, and generated code

`main_suf.py` now accepts a candidate only when the solver returns, reports
success when status is available, all values are finite, total violation is
below `feasibility_tol`, and every radius is at least `-rho_tol`. Rejected
candidates do not advance the MPC state, replace the accepted trajectory or
contact context, or enter SUF statistics. Constraint maxima are available for
integration, RNEA, bounds, contact/swing, nominal friction, and every SUF group.
The `to_function` and generated paths pass the primal initial vector but not
`lam_g`; contact-aware mode and rejected solves nevertheless clear the stored
interpreted-path multipliers.

Fatrop C generation completed and preserved the same interleaved layout. The
repository's default `-O3` compilation of the 59 MB generated source was killed
by the local OOM limit. A diagnostic `-O0` build succeeded; loading that shared
library produced CV `4.27e-13` and radii `[31.168924, 27.275379]`, identical to
the interpreted stand result. Generated sources and the temporary diagnostic
library were not retained in the repository.

## Remaining limitations

- `soc_squared` remains available for exact-model comparison but is not a
  reliable real-time NLP representation at a true zero radius. Its failed
  candidates must not be reported.
- `box_inner` is deliberately conservative; its radius is a certified inner
  approximation, not the exact Euclidean-ball optimum.
- The contact-aware warm start projects only base acceleration locally. It does
  not solve a larger state/force projection, so integration residual can remain
  at the initial guess even though the final candidate is feasible.
- Default `-O3` generated-code compilation needs more memory (or a less
  aggressive compilation setting) than was available locally.
