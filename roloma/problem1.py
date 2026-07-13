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
    Problem1AcceptanceThresholds,
    Problem1Options,
    Problem1Regularization,
    Problem1Transcription,
    ResidualReport,
    SolverMetadata,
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


def result_meets_problem1_acceptance(
    result: TrajectoryResult, options: Problem1Options
) -> bool:
    """Apply the acceptance thresholds stored with the run configuration."""
    residuals = result.residuals
    thresholds = options.acceptance
    return bool(
        result.solver.success
        and residuals.maximum_equality_residual <= thresholds.equality
        and residuals.maximum_inequality_violation <= thresholds.inequality
        and residuals.stance_foot_position_error <= thresholds.stance_position
        and residuals.end_effector_position_error
        <= thresholds.end_effector_position
        and residuals.end_effector_orientation_error
        <= thresholds.end_effector_orientation
        and residuals.boundary_velocity_norm <= thresholds.boundary_velocity
    )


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


def _file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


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
                "sha256": _file_sha256(path),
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
        "accepted": result_meets_problem1_acceptance(result, options),
        "objective_value": result.solver.objective_value,
        "iteration_count": result.solver.iteration_count,
        "wall_clock_time_seconds": result.solver.wall_clock_time_seconds,
        "solver_error": result.solver.error,
        "solver_options": {
            "max_iterations": options.max_iterations,
            "tolerance": options.tolerance,
            "acceptable_tolerance": options.acceptable_tolerance,
            "hessian_approximation": "limited-memory",
            "base_velocity_limit": list(options.base_velocity_limit),
        },
        "objective_configuration": options.regularization.to_dict(),
        "acceptance_thresholds": options.acceptance.to_dict(),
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


def load_problem1_artifacts(output_dir: Path) -> TrajectoryResult:
    """Load a saved trajectory after verifying every recorded file hash."""
    output_dir = Path(output_dir)
    manifest = json.loads((output_dir / "manifest.json").read_text())
    expected_files = {
        "config.json",
        "residuals.json",
        "raw_result.npz",
        "solver.log",
    }
    recorded_files = {item["path"] for item in manifest.get("outputs", [])}
    if recorded_files != expected_files:
        raise ValueError(
            f"Artifact manifest files {recorded_files}, expected {expected_files}"
        )
    for item in manifest["outputs"]:
        relative = Path(item["path"])
        if relative.name != item["path"]:
            raise ValueError(f"Unsafe artifact path: {item['path']}")
        path = output_dir / relative
        if _file_sha256(path) != item["sha256"]:
            raise ValueError(f"Artifact hash mismatch: {relative}")

    residual_values = json.loads((output_dir / "residuals.json").read_text())
    residuals = ResidualReport(**residual_values)
    for key, value in residual_values.items():
        if manifest.get(key) != value:
            raise ValueError(f"Manifest/residual mismatch for {key}")

    with np.load(output_dir / "raw_result.npz", allow_pickle=False) as arrays:
        raw = {key: np.array(arrays[key], copy=True) for key in arrays.files}
    problem = manifest["problem"]
    solver = SolverMetadata(
        name=str(manifest["solver"]),
        version=str(manifest["solver_version"]),
        status=str(manifest["solver_status"]),
        success=bool(manifest["success"]),
        objective_value=manifest["objective_value"],
        iteration_count=manifest["iteration_count"],
        wall_clock_time_seconds=float(manifest["wall_clock_time_seconds"]),
        error=manifest.get("solver_error"),
        decision_variables=int(problem["decision_variables"]),
        constraints=int(problem["constraints"]),
        jacobian_nonzeros=int(problem["jacobian_nonzeros"]),
    )
    return TrajectoryResult(
        time=raw["time"],
        q=raw["q"],
        v=raw["v"],
        a=raw["a"],
        tau=raw["tau"],
        contact_forces=raw["lambda"],
        contact_active=raw["contact_active"].astype(bool),
        foot_targets=raw["foot_targets"],
        solver=solver,
        residuals=residuals,
    )


__all__ = [
    "Problem1Options",
    "Problem1Regularization",
    "Problem1AcceptanceThresholds",
    "Problem1Transcription",
    "TrajectoryResult",
    "solve_problem1",
    "validate_result",
    "write_problem1_artifacts",
    "load_problem1_artifacts",
    "result_meets_problem1_acceptance",
]
