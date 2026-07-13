# RoLoMa Reproduction Status

Last updated: 2026-07-13

## Overall status

**Phase 0 clean installation is VERIFIED, but its baseline-solver evidence is
REOPENED after a smoke-runner initialization error. Phases 1--3 remain
VERIFIED. Phase 4 joint NLP Problem 3 is PARTIALLY VERIFIED: correctness,
feasibility, independent SUF, non-worsening, and repeatability pass, but the
predefined 1% SUF improvement does not.**

| Component | Status | Evidence |
|---|---|---|
| AGENTS.md reviewed | VERIFIED | Root instructions read in full |
| Repository structure and entrypoint | VERIFIED | `main.py`, `optimization/`, `dynamics/`, `utils/`, robot assets inspected |
| Paper Sections 3.1–3.6 and experiments | VERIFIED | Local 19-page PDF read; Eqs. (1)–(22) extracted and checked visually |
| B2 model loading | VERIFIED | `nq=19`, `nv=18`, `nj=12` |
| B2+Z1 four-axis loading | VERIFIED | `nq=23`, `nv=22`, `nj=16`, mass 77.2683 kg |
| B2+Z1 six-axis loading | VERIFIED | `nq=25`, `nv=24`, `nj=18`, expected foot/gripper frames |
| Existing solver entry | VERIFIED for one correctly initialized moving solve | Fatrop success in 5 iterations, violation `5.126e-10`; Ipopt success in 16, violation `1.213e-10` |
| Clean environment resolution | PARTIALLY VERIFIED | networked conda dry-run solved; no environment created |
| Clean environment install | VERIFIED | `/tmp/wb-mpc-phase0-clean` created from `environment.lock.yml`; clean tests passed |
| Historical Phase 0 artifacts | INVALID_HARNESS | omitted pre-OCP `computeAllTerms`, captured `mass=-1.0`; exclude from comparisons |
| Correctly initialized default convergence | VERIFIED diagnostic / artifacts NOT VERIFIED | current-env single shot succeeds with both Fatrop and Ipopt; clean manifest rerun pending |
| Six-axis B2+Z1 model contract | VERIFIED | `nq=25,nv=24,nj=18`, expected frames, current 42-test suite passes |
| Manifold/RNEA/Jacobian units | VERIFIED | max inspected errors `1.096e-16`, `4.263e-14`, `5.154e-11` |
| Four-sided friction pyramid | VERIFIED at unit level | inside/boundary/outside/negative-normal and stacked tests pass |
| NLP Problem 1 | VERIFIED for Phase 2 | Static and 4 s standing reach solve; configurable objective/gates; swing-zero unit solve; deterministic repeat; hash-checked replay; independent maxima `2.842e-14` and `1.421e-13`; 24 tests pass |
| NLP Problem 2 / SUF | VERIFIED for Phase 3 | Fixed static and eight-control-knot Phase 2 inputs; `rho/K_lambda/K_tau`; explicit Ipopt success; original-norm residual max `2.132e-14`; three required sanity checks plus analytic/rotation/swing/node tests; unchanged input hashes; curve/artifacts saved |
| NLP Problem 3 | PARTIALLY VERIFIED for Phase 4 | Shared Problem 1/2 composition; both trajectories feasible; joint/independent `rho` max difference `7.735e-11 N`; independent sums both `360.581395207 N`; deterministic repeat difference `0`; planned 1% gain not supported |
| Contact switching reproduction | PARTIALLY VERIFIED at unit level | Problem 1 swing force and Problem 2 swing `K_lambda` block are exactly zero in static fixtures; multi-phase schedule remains Phase 5 |
| Disturbance simulation | NOT VERIFIED / NOT IMPLEMENTED | no physics simulator backend |
| Paper numerical reproduction | NOT VERIFIED | no original assets or saved results |

## Current blockers

1. Exact ANYmal+Kinova tasks and trajectories are unavailable.
2. MuJoCo dependency approval is deferred until Phase 6.
3. Baseline constraint categories cannot be separated with the current OCP;
   Phase 0 reports unavailable categories as NOT VERIFIED.
4. Phase 0 must regenerate main-equivalent baseline artifacts before any
   Phase 6 cross-method comparison.

The local Ferrolho et al. (2020) PDF has been checked in full; Sec. V and
Eqs. (16)–(34) are mapped in `phase_03.md`. The four-second task is a B2+Z1
**APPROXIMATION** with fixed base and prescribed hand poses; it does not verify
the paper's ANYmal+Kinova trajectory, absolute SUF, or timing.

## Next entry condition

Phase 5 must not reinterpret the zero Phase 4 gain as success. It may begin
only with explicit approval and a prescribed contact schedule that preserves
the verified shared Problem 1/2/3 constraints. Before Phase 6 or any baseline
comparison, the Phase 0 harness and artifacts must pass the remediation gate in
`reports/baseline_initialization_erratum.md`.
