# RoLoMa Reproduction Status

Last updated: 2026-07-13

## Overall status

**Phases 0, 1, and 2 VERIFIED. RoLoMa NLP Problem 1 is implemented for
full-stance tasks. Problems 2 and 3 have not started.**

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
| Six-axis B2+Z1 model contract | VERIFIED | `nq=25,nv=24,nj=18`, expected frames, current 24-test suite passes |
| Manifold/RNEA/Jacobian units | VERIFIED | max inspected errors `1.096e-16`, `4.263e-14`, `5.154e-11` |
| Four-sided friction pyramid | VERIFIED at unit level | inside/boundary/outside/negative-normal and stacked tests pass |
| NLP Problem 1 | VERIFIED for Phase 2 | Static and 4 s standing reach solve; configurable objective/gates; swing-zero unit solve; deterministic repeat; hash-checked replay; independent maxima `2.842e-14` and `1.421e-13`; 24 tests pass |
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

Phase 2 has no active blocker. The four-second task is a B2+Z1
**APPROXIMATION** with fixed base and prescribed hand poses; it does not verify
the paper's ANYmal+Kinova trajectory, forces, or timing.

## Next entry condition

Before accepting Phase 3, obtain and check the Ferrolho et al. (2020) SUF
derivation referenced by paper Eqs. (16)–(19). Phase 3 (repository phase,
paper NLP Problem 2) must consume saved Problem 1 artifacts without changing
their trajectories.
