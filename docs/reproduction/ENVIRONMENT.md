# Reproduction Environment

## Observed host (2026-07-10)

- OS: Ubuntu 22.04.5 LTS, Linux 6.8.0-124-generic, x86_64;
- CPU: AMD Ryzen 9 7940H, 8 cores / 16 threads;
- memory: 14 GiB;
- graphics devices: NVIDIA PCI device `28e0` and AMD/ATI PCI device `15bf`;
- NVIDIA driver/query: **NOT VERIFIED** (`nvidia-smi` could not communicate
  with a driver);
- branch: `reproduce/roloma`;
- inspected commit: `6b89da4580126a317d2bccc53302f0f31447e02b`.

## Existing `wb-mpc` environment

| Package | Observed version | Status |
|---|---:|---|
| Python | 3.12.13 | VERIFIED import |
| Pinocchio | 3.3.0 | VERIFIED import |
| CasADi | 3.6.7 | VERIFIED import |
| NumPy | 2.5.1 | VERIFIED import |
| SciPy | 1.18.0 | VERIFIED import |
| OSQP | 0.6.7.post3 | VERIFIED import |
| Matplotlib | 3.11.0 | VERIFIED import |
| meshcat-python | 0.3.2 | VERIFIED import |
| Ipopt | 3.14.17 | solver loaded |
| libfatrop | 0.0.4 | solver loaded |

The original environment was pre-existing. Phase 0 subsequently created
`/tmp/wb-mpc-phase0-clean` from `environment.lock.yml`, imported all required
libraries, and ran the full Phase 0 tests successfully. Clean installation is
therefore **VERIFIED** for Ubuntu 22.04 linux-64 on 2026-07-10.

## Installation findings

The README command is invalid for an environment YAML:

```text
conda create -f environment.yaml
CondaValueError: could not parse 'name: wb-mpc'
```

The intended command is:

```bash
conda env create -f environment.yaml
conda activate wb-mpc
```

During the initial documentation probe, a writable temporary package cache let
the corrected command complete a networked dependency-resolution dry run on
linux-64; that probe itself created no environment. Phase 0 later created and
tested the clean prefix recorded above, so clean installation is now
**VERIFIED historically** for the locked environment.

`environment.yaml` pins only Python and Pinocchio directly. CasADi, NumPy,
SciPy, Ipopt and libfatrop are runtime requirements used by the source but are
transitive or unpinned there. Phase 0 therefore added the reviewed
`environment.lock.yml` without upgrading dependencies silently.

The first clean install from a conda-forge-only exact lock failed because the
observed working environment uses `conda-forge::matplotlib` together with
`defaults::matplotlib-base`. The lock therefore names `defaults` and the
channel-qualified matplotlib-base package explicitly rather than relying on
the user's implicit conda configuration.

## Baseline probes and 2026-07-13 erratum

The original Phase 0 default four-axis, 14-node RNEA probes reported:

| Solver | Status | Iterations | Wall time | Constraint violation |
|---|---|---:|---:|---:|
| Fatrop | `success=False`, unknown return | reported 0 | 0.141 s solve call | `5.349e2` |
| Ipopt | `Maximum_Iterations_Exceeded` | 100 | 1.77 s | `4.338e2` |

Static-stand Ipopt probe reached `1.267e-5` constraint violation at the
100-iteration limit but still returned failure. These probes establish that
the entry and solver plugins run; they do not establish baseline behavior.

Phase 0 added a static smoke configuration that changed only Ipopt's iteration
limit to 500 and tolerance to `1e-6`. It returned `Solve_Succeeded` after 121
iterations with objective `1034.2007642` and aggregate constraint violation
`2.132e-13`.

These three results were later found to use an invalid harness initialization:
the builder omitted `main.py`'s pre-OCP `pin.computeAllTerms` call, so the OCP
read `data.mass[0] == -1.0` instead of `77.26826983000421 kg`. They remain
useful failure diagnostics but are **INVALID AS MAIN-EQUIVALENT BASELINE
EVIDENCE**.

On 2026-07-13, the existing `wb-mpc` environment repeated the moving target
with the true `main.py` initialization order and original solver options:

| Solver | Status | Iterations | Constraint violation |
|---|---|---:|---:|
| Fatrop | success / return `0` | 5 | `5.126e-10` |
| Ipopt | `Solve_Succeeded` | 16 | `1.213e-10` |

The remediation then recreated `/tmp/wb-mpc-phase0-clean` from
`environment.lock.yml` and verified Python 3.12.13, Pinocchio 3.3.0, CasADi
3.6.7, NumPy 2.5.1 and SciPy 1.18.0. The corrected clean-prefix results are:

| Scenario | Solver | Status / iterations | Objective | Constraint violation |
|---|---|---|---:|---:|
| moving single solve | Fatrop | success / 5 | `3221.0611233` | `5.126e-10` |
| moving single solve | Ipopt | success / 16 | `3221.0611236` | `1.213e-10` |
| static single solve | Ipopt | success / 62 | `16.3977225` | `1.990e-13` |
| moving MPC core | Fatrop, 200 loops | 200/200 success, 728 total iterations | final `12389.6019388` | max `3.361e-6` |

The 200-loop run had mean aggregate violation `1.961e-7`; exact load-dependent
wall times are recorded in its manifest. It verifies the no-viewer optimizer/state-update sequence, not
physics tracking, contact simulation, hardware behavior, or MeshCat playback.
Corrected artifacts are under `results/phase_00/`; historical invalid artifacts
are isolated under `results/phase_00/invalid_harness/`. See
`reports/baseline_initialization_erratum.md`.

## Reproducibility requirements

Phase 0 must record an actual clean-prefix installation, explicit package
builds, solver plugin status, OS/CPU information, commands, logs, and a rollback
procedure. Matplotlib jobs must set `MPLCONFIGDIR` to a writable result/cache
directory because the default user config directory was not writable during
inspection.

MuJoCo is not installed or added in this documentation change. Phase 6 may pin
`mujoco==3.10.0` only after a separate dependency approval recording reason,
Apache-2.0 license, compatibility impact, and rollback.

## Phase 2 solver environment (2026-07-13)

Problem 1 was implemented and verified in the existing `wb-mpc` environment:
Python 3.12.13, Pinocchio 3.3.0, CasADi 3.6.7, SciPy 1.18.0, and Ipopt 3.14.17.
No dependency was added, removed, or upgraded. Ipopt used its limited-memory
BFGS Hessian approximation for the accepted runs; the exact-Hessian failure is
recorded in the Phase 2 report.

## Phase 3 solver environment (2026-07-13)

Fixed-trajectory Problem 2 used the same Python 3.12.13, Pinocchio 3.3.0,
CasADi 3.6.7, SciPy 1.18.0, Matplotlib 3.10.8, and Ipopt 3.14.17 environment.
The formal runs used the x86_64 host's AMD Ryzen 9 7940H (16 logical CPUs);
the solver was CPU-only. No GPU was used, and NVIDIA-SMI could not communicate
with an NVIDIA driver.
No dependency was added, removed, or upgraded. Ipopt used exact derivatives for
the linear/quadratic fixed-matrix transcription. `bound_relax_factor=0` is a
required recorded option so the independently checked original-norm cone
residuals are not hidden by Ipopt's default bound relaxation. SciPy HiGHS was
used only by the direction-sampling test oracle, not by the formal SUF solver.

## Phase 4 solver environment (2026-07-13)

Joint Problem 3 used the same existing environment: Python 3.12.13, Pinocchio
3.3.0, CasADi 3.6.7, NumPy 2.4.1, SciPy 1.18.0, Matplotlib 3.10.8, and Ipopt
3.14.17 on the AMD Ryzen 9 7940H host. It was CPU-only. No dependency was
added, removed, or upgraded. The joint solver used limited-memory BFGS, zero
Ipopt bound relaxation, the same feasibility tolerances as Problem 1, and an
independent exact-derivative Problem 2 solve as the SUF correctness oracle.
