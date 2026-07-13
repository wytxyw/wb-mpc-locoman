"""Public solver and artifact API for RoLoMa NLP Problem 1."""

from __future__ import annotations

import datetime as dt
import hashlib
import importlib.metadata
import json
import platform
from pathlib import Path
import subprocess
import sys
from typing import Any, Mapping

import numpy as np

from roloma.model import RoLoMaModel
from roloma.transcription import (
    Problem1Options,
    Problem1Transcription,
    TrajectoryResult,
    validate_result,
)
from tasks.spec import TaskSpec


def _conda_package_version(package: str) -> str:
    for metadata_path in sorted(
        (Path(sys.prefix) / "conda-meta").glob(f"{package}-*.json")
    ):
        try:
            return str(json.loads(metadata_path.read_text())["version"])
        except (KeyError, OSError, json.JSONDecodeError):
            continue
    return "NOT VERIFIED"


def solver_version() -> str:
    try:
        casadi_version = importlib.metadata.version("casadi")
    except importlib.metadata.PackageNotFoundError:
        casadi_version = "NOT VERIFIED"
    return f"Ipopt {_conda_package_version('ipopt')} via CasADi {casadi_version}"


def solve_problem1(
    model: RoLoMaModel,
    task: TaskSpec,
    options: Problem1Options | None = None,
) -> TrajectoryResult:
    """Build and solve paper Problem 1 with the reference Ipopt backend."""
    transcription = Problem1Transcription(model, task, options)
    return transcription.solve(solver_version=solver_version())


def _git_metadata() -> tuple[str, bool]:
    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip()
        dirty = bool(
            subprocess.check_output(
                ["git", "status", "--porcelain"], text=True
            ).strip()
        )
        return commit, dirty
    except (OSError, subprocess.CalledProcessError):
        return "NOT VERIFIED", True


def _json_value(value: Any) -> Any:
    if isinstance(value, (np.integer, np.floating)):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(f"Cannot serialize {type(value).__name__}")


def _write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2, default=_json_value) + "\n")


def write_problem1_artifacts(
    output_dir: Path,
    result: TrajectoryResult,
    task: TaskSpec,
    options: Problem1Options,
    *,
    source_config: Mapping[str, Any],
    source_config_path: str,
) -> None:
    """Write the required manifest/config/NPZ/residual/log artifact set."""
    output_dir.mkdir(parents=True, exist_ok=True)
    config_path = output_dir / "config.json"
    residuals_path = output_dir / "residuals.json"
    raw_path = output_dir / "raw_result.npz"
    solver_log_path = output_dir / "solver.log"

    _write_json(config_path, source_config)
    _write_json(residuals_path, result.residuals.to_dict())
    np.savez_compressed(
        raw_path,
        time=result.time,
        q=result.q,
        v=result.v,
        a=result.a,
        tau=result.tau,
        **{"lambda": result.contact_forces},
        contact_active=result.contact_active,
        foot_targets=result.foot_targets,
    )
    if not solver_log_path.exists():
        _write_json(solver_log_path, result.solver.to_dict())

    outputs = []
    for path in (config_path, residuals_path, raw_path, solver_log_path):
        outputs.append(
            {
                "path": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            }
        )

    commit, dirty = _git_metadata()
    manifest = {
        "git_commit": commit,
        "git_dirty": dirty,
        "experiment": task.name,
        "method": "roloma_nlp_problem_1",
        "config": config_path.name,
        "source_config": source_config_path,
        "seed": task.seed,
        "timestamp_utc": dt.datetime.now(dt.UTC).isoformat(),
        "machine": platform.platform(),
        "python_version": platform.python_version(),
        "solver": result.solver.name,
        "solver_version": result.solver.version,
        "solver_status": result.solver.status,
        "success": result.solver.success,
        "objective_value": result.solver.objective_value,
        "iteration_count": result.solver.iteration_count,
        "wall_clock_time_seconds": result.solver.wall_clock_time_seconds,
        "solver_options": {
            "max_iterations": options.max_iterations,
            "tolerance": options.tolerance,
            "acceptable_tolerance": options.acceptable_tolerance,
            "hessian_approximation": "limited-memory",
            "base_velocity_limit": list(options.base_velocity_limit),
        },
        "problem": {
            "duration": task.duration,
            "segments": task.segments,
            "knots": task.knots,
            "step": task.step,
            "decision_variables": result.solver.decision_variables,
            "constraints": result.solver.constraints,
            "jacobian_nonzeros": result.solver.jacobian_nonzeros,
        },
        **result.residuals.to_dict(),
        "random_seed": task.seed,
        "configuration_file": source_config_path,
        "outputs": outputs,
    }
    _write_json(output_dir / "manifest.json", manifest)


__all__ = [
    "Problem1Options",
    "Problem1Transcription",
    "TrajectoryResult",
    "solve_problem1",
    "validate_result",
    "write_problem1_artifacts",
]
