# RoLoMa Reproduction Status

Last updated: 2026-07-10

## Overall status

**Phases 0 and 1 VERIFIED. Phase 2 has not started. No RoLoMa NLP has been
implemented.**

| Component | Status | Evidence |
|---|---|---|
| AGENTS.md reviewed | VERIFIED | Root instructions read in full |
| Repository structure and entrypoint | VERIFIED | `main.py`, `optimization/`, `dynamics/`, `utils/`, robot assets inspected |
| Paper Sections 3.1–3.6 and experiments | VERIFIED | Local 19-page PDF read; Eqs. (1)–(22) extracted and checked visually |
| B2 model loading | VERIFIED | `nq=19`, `nv=18`, `nj=12` |
| B2+Z1 four-axis loading | VERIFIED | `nq=23`, `nv=22`, `nj=16`, mass 77.2683 kg |
| B2+Z1 six-axis loading | VERIFIED | `nq=25`, `nv=24`, `nj=18`, expected foot/gripper frames |
| Existing solver entry | PARTIALLY VERIFIED | Fatrop and Ipopt calls execute but inspected problems did not report success |
| Clean environment resolution | PARTIALLY VERIFIED | networked conda dry-run solved; no environment created |
| Clean environment install | VERIFIED | `/tmp/wb-mpc-phase0-clean` created from `environment.lock.yml`; clean tests passed |
| Baseline smoke convergence | VERIFIED | static Ipopt: `Solve_Succeeded`, 121 iterations, violation `2.132e-13` |
| Original default convergence | NOT VERIFIED | Fatrop and Ipopt default moving-target probes failed |
| Six-axis B2+Z1 model contract | VERIFIED | `nq=25,nv=24,nj=18`, expected frames, 14-test suite passes |
| Manifold/RNEA/Jacobian units | VERIFIED | max inspected errors `1.096e-16`, `4.263e-14`, `5.154e-11` |
| Four-sided friction pyramid | VERIFIED at unit level | inside/boundary/outside/negative-normal and stacked tests pass |
| NLP Problem 1 | NOT VERIFIED / NOT IMPLEMENTED | existing MPC is not paper-equivalent |
| NLP Problem 2 / SUF | NOT VERIFIED / NOT IMPLEMENTED | no `rho/K_lambda/K_tau` symbols found |
| NLP Problem 3 | NOT VERIFIED / NOT IMPLEMENTED | no combined robust optimizer found |
| Contact switching reproduction | NOT VERIFIED | periodic gait flags exist, paper constraints do not |
| Disturbance simulation | NOT VERIFIED / NOT IMPLEMENTED | no physics simulator backend |
| Paper numerical reproduction | NOT VERIFIED | no original assets or saved results |

## Current blockers

1. The Ferrolho et al. 2020 SUF derivation is not stored locally and must be
   consulted before accepting Phase 3.
2. Exact ANYmal+Kinova tasks and trajectories are unavailable.
3. MuJoCo dependency approval is deferred until Phase 6.
4. Baseline constraint categories cannot be separated with the current OCP;
   Phase 0 reports unavailable categories as NOT VERIFIED.

## Next entry condition

Begin Phase 2 NLP Problem 1. No RoLoMa compatibility claim
is allowed until the corresponding row in
`PAPER_TRACEABILITY.md` names implementation and passing test symbols.
