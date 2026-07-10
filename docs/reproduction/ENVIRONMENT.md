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

The environment was pre-existing. Its creation from this repository is **NOT
VERIFIED**.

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

## Baseline probes

Default four-axis, 14-node RNEA problem:

| Solver | Status | Iterations | Wall time | Constraint violation |
|---|---|---:|---:|---:|
| Fatrop | `success=False`, unknown return | reported 0 | 0.141 s solve call | `5.349e2` |
| Ipopt | `Maximum_Iterations_Exceeded` | 100 | 1.77 s | `4.338e2` |

Static-stand Ipopt probe reached `1.267e-5` constraint violation at the
100-iteration limit but still returned failure. These probes establish that
the entry and solver plugins run; they do not establish convergence.

## Reproducibility requirements

Phase 0 must record an actual clean-prefix installation, explicit package
builds, solver plugin status, OS/CPU information, commands, logs, and a rollback
procedure. Matplotlib jobs must set `MPLCONFIGDIR` to a writable result/cache
directory because the default user config directory was not writable during
inspection.

MuJoCo is not installed or added in this documentation change. Phase 6 may pin
`mujoco==3.10.0` only after a separate dependency approval recording reason,
Apache-2.0 license, compatibility impact, and rollback.
