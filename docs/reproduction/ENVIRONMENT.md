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

With a writable temporary package cache, the corrected command completed a
networked dependency-resolution dry run on linux-64. No environment was
created and no package was installed. Therefore dependency solvability is
**PARTIALLY VERIFIED** and clean installation remains **NOT VERIFIED**.

`environment.yaml` pins only Python and Pinocchio directly. CasADi, NumPy,
SciPy, Ipopt and libfatrop are runtime requirements used by the source but are
currently transitive or unpinned. Phase 0 will produce a reviewed explicit
lock without upgrading dependencies silently.

The first clean install from a conda-forge-only exact lock failed because the
observed working environment uses `conda-forge::matplotlib` together with
`defaults::matplotlib-base`. The lock therefore names `defaults` and the
channel-qualified matplotlib-base package explicitly rather than relying on
the user's implicit conda configuration.

## Baseline probes

Default four-axis, 14-node RNEA problem:

| Solver | Status | Iterations | Wall time | Constraint violation |
|---|---|---:|---:|---:|
| Fatrop | `success=False`, unknown return | reported 0 | 0.141 s solve call | `5.349e2` |
| Ipopt | `Maximum_Iterations_Exceeded` | 100 | 1.77 s | `4.338e2` |

Static-stand Ipopt probe reached `1.267e-5` constraint violation at the
100-iteration limit but still returned failure. These probes establish that
the entry and solver plugins run; they do not establish convergence.

Phase 0 added a transparent static smoke configuration that changes only
Ipopt's iteration limit to 500 and tolerance to `1e-6`. In the clean
environment it returned `Solve_Succeeded` after 121 iterations with objective
`1034.2007642` and aggregate constraint violation `2.132e-13`. The default
moving-target configurations remain **NOT VERIFIED** because their original
settings still fail.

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
