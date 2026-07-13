"""Headless smoke runner for the unmodified wb-mpc baseline formulation.

This module changes solver iteration/tolerance settings only when requested.
It does not change the baseline variables, dynamics, constraints, or objective.
"""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import hashlib
import importlib.metadata
import json
import platform
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import casadi as ca
import numpy as np
import pinocchio as pin

from args import DYN_ARGS, SOLVER_ARGS
from optimization import make_ocp
from utils.robot import B2_Z1


DEFAULT_CONSTRAINT_TOLERANCE = 1e-3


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


def _package_version(distribution: str) -> str:
    try:
        return importlib.metadata.version(distribution)
    except importlib.metadata.PackageNotFoundError:
        return "NOT VERIFIED"


def _conda_package_version(package: str) -> str:
    metadata_dir = Path(sys.prefix) / "conda-meta"
    for metadata_path in sorted(metadata_dir.glob(f"{package}-*.json")):
        try:
            return str(json.loads(metadata_path.read_text())["version"])
        except (KeyError, OSError, json.JSONDecodeError):
            continue
    return "NOT VERIFIED"


def _json_scalar(value: Any) -> Any:
    if isinstance(value, (np.integer, np.floating)):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value


def build_baseline_ocp(
    scenario: str,
    *,
    nodes: int = 14,
    tau_nodes: int = 3,
):
    """Build a baseline OCP using the same model and formulation as main.py."""
    if scenario not in {"default", "static"}:
        raise ValueError(f"Unsupported scenario: {scenario}")

    robot = B2_Z1(reference_pose="standing_with_arm_up", arm_joints=4)
    gait = "trot" if scenario == "default" else "stand"
    robot.set_gait_sequence(gait, 0.8)

    # Match main.py's initialization order. OCP.__init__ reads data.mass[0],
    # which is Pinocchio's -1 sentinel until composite-body terms are computed.
    pin.computeAllTerms(
        robot.model,
        robot.data,
        robot.q0,
        np.zeros(robot.model.nv),
    )

    ocp = make_ocp(
        dynamics="whole_body_rnea",
        dyn_args=DYN_ARGS["whole_body_rnea"],
        robot=robot,
        nodes=nodes,
        tau_nodes=tau_nodes,
        warm_start=True,
    )
    ocp.set_time_params(0.015, 0.08)
    ocp.set_swing_params(0.07, [0.1, -0.2])
    if scenario == "default":
        ocp.set_tracking_targets(
            np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]),
            np.array([0.1, 0.0, -0.2]),
            np.zeros(3),
        )
    else:
        ocp.set_tracking_targets(np.zeros(6), np.zeros(3), np.zeros(3))
    ocp.update_params(ocp.x_nom, 0.0)
    return robot, ocp


def _iteration_count(stats: dict[str, Any], solver: str) -> int | None:
    """Return the most informative iteration count exposed by CasADi."""
    candidates = [stats.get("iter_count")]
    backend_stats = stats.get(solver)
    if isinstance(backend_stats, dict):
        candidates.append(backend_stats.get("iterations_count"))
    numeric = [int(value) for value in candidates if value is not None]
    return max(numeric) if numeric else None


def _initial_force_target_diagnostics(ocp: Any) -> dict[str, Any]:
    """Describe the nominal force target and node-zero contact mask."""
    force_target = np.asarray(ocp.opti.value(ocp.f_des)).reshape(-1)[:12]
    force_target = force_target.reshape(4, 3)
    active = np.asarray(ocp.opti.value(ocp.contact_schedule))[:, 0] > 0.5
    return {
        "interpretation": (
            "f_des is the unmasked nominal cost target; swing-force zeroing "
            "is enforced separately by contact constraints and warm starts."
        ),
        "active_contacts": int(np.count_nonzero(active)),
        "swing_contacts": int(np.count_nonzero(~active)),
        "active_vertical_force_sum_n": float(
            np.sum(force_target[active, 2])
        ),
        "swing_vertical_force_targets_n": force_target[~active, 2].tolist(),
        "robot_weight_n": float(ocp.mass * 9.81),
    }


def run_smoke(
    *,
    scenario: str,
    solver: str,
    nodes: int = 14,
    tau_nodes: int = 3,
    max_iter: int | None = None,
    tolerance: float | None = None,
    seed: int = 0,
) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    """Build and solve one baseline OCP, returning metadata and raw arrays."""
    np.random.seed(seed)
    robot, ocp = build_baseline_ocp(
        scenario, nodes=nodes, tau_nodes=tau_nodes
    )

    solver_args = copy.deepcopy(SOLVER_ARGS[solver])
    if solver in {"ipopt", "fatrop"}:
        if max_iter is not None:
            solver_args["opts"][f"{solver}.max_iter"] = max_iter
        if tolerance is not None:
            solver_args["opts"][f"{solver}.tol"] = tolerance

    started = time.perf_counter()
    error = None
    sol_x = None
    stats: dict[str, Any] = {}
    objective = None
    constraint_violation = None
    g_value = np.empty(0)

    try:
        ocp.init_solver(solver, solver_args)
        params = ocp.get_solver_params()
        sol_x = ocp.solver_function(*params)
        stats = ocp.solver_function.stats()
        stacked_params = ocp.opti.value(ocp.opti.p)
        g, lbg, ubg = ocp.g_data(sol_x, stacked_params)
        constraint_violation = float(
            ocp.constr_viol_norm_inf(g, lbg, ubg)
        )
        objective_fn = ca.Function(
            "phase0_objective", [ocp.opti.x, ocp.opti.p], [ocp.opti.f]
        )
        objective = float(objective_fn(sol_x, stacked_params))
        g_value = np.asarray(g).reshape(-1)
    except Exception as exc:  # preserve a failure artifact for diagnosis
        error = f"{type(exc).__name__}: {exc}"

    elapsed = time.perf_counter() - started
    success = bool(stats.get("success", False)) and error is None
    return_status = stats.get("return_status", "EXCEPTION" if error else None)
    iteration_count = _iteration_count(stats, solver)

    commit, dirty = _git_metadata()
    backend_version = (
        _conda_package_version("ipopt")
        if solver == "ipopt"
        else _conda_package_version("libfatrop")
    )
    summary = {
        "experiment": "phase_00_baseline_smoke",
        "method": "wb_mpc_original_baseline",
        "scenario": scenario,
        "seed": seed,
        "solver": solver,
        "solver_version": (
            f"{solver} {backend_version} via CasADi {_package_version('casadi')}"
        ),
        "solver_status": str(return_status),
        "success": success,
        "objective_value": objective,
        "iteration_count": iteration_count,
        "wall_clock_time_seconds": elapsed,
        "primal_feasibility": constraint_violation,
        "maximum_equality_residual": None,
        "maximum_inequality_violation": constraint_violation,
        "maximum_joint_limit_violation": None,
        "maximum_torque_limit_violation": None,
        "maximum_friction_constraint_violation": None,
        "end_effector_task_error": None,
        "constraint_metrics_note": (
            "The baseline has no constraint-category registry; unavailable "
            "categories are explicitly NOT VERIFIED in Phase 0."
        ),
        "error": error,
        "git_commit": commit,
        "git_dirty": dirty,
        "timestamp_utc": dt.datetime.now(dt.UTC).isoformat(),
        "machine": platform.platform(),
        "python_version": platform.python_version(),
        "model": {
            "nq": robot.nq,
            "nv": robot.nv,
            "nj": robot.nj,
            "nf": robot.nf,
            "mass_kg": float(ocp.mass),
            "initialization": "main_equivalent_computeAllTerms_before_make_ocp",
            "initial_force_target": _initial_force_target_diagnostics(ocp),
            "foot_frames": [
                robot.model.frames[index].name for index in robot.foot_frames
            ],
            "arm_ee_frame": robot.model.frames[robot.arm_ee_frame].name,
        },
        "problem": {
            "nodes": nodes,
            "tau_nodes": tau_nodes,
            "decision_variables": int(ocp.opti.nx),
            "constraints": int(ocp.opti.ng),
            "parameters": int(ocp.opti.np),
            "max_iter": max_iter,
            "tolerance": tolerance,
        },
    }
    arrays = {
        "stacked_solution": (
            np.asarray(sol_x).reshape(-1) if sol_x is not None else np.empty(0)
        ),
        "constraints": g_value,
    }
    return summary, arrays


def run_mpc_sequence(
    *,
    solver: str = "fatrop",
    loops: int = 200,
    nodes: int = 14,
    tau_nodes: int = 3,
    max_iter: int | None = None,
    tolerance: float | None = None,
    seed: int = 0,
) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    """Run the moving-target baseline MPC core without viewer or playback."""
    if loops <= 0:
        raise ValueError("loops must be positive")
    np.random.seed(seed)
    robot, ocp = build_baseline_ocp(
        "default", nodes=nodes, tau_nodes=tau_nodes
    )
    solver_args = copy.deepcopy(SOLVER_ARGS[solver])
    # Suppress one CasADi timing table per MPC loop; numerical options remain
    # identical to main.py.
    solver_args["opts"].setdefault("print_time", False)
    if max_iter is not None:
        solver_args["opts"][f"{solver}.max_iter"] = max_iter
    if tolerance is not None:
        solver_args["opts"][f"{solver}.tol"] = tolerance
    ocp.init_solver(solver, solver_args)
    objective_fn = ca.Function(
        "phase0_mpc_objective", [ocp.opti.x, ocp.opti.p], [ocp.opti.f]
    )

    x_init = np.asarray(ocp.x_nom).copy()
    solve_times: list[float] = []
    violations: list[float] = []
    objectives: list[float] = []
    iterations: list[int] = []
    statuses: list[str] = []
    success_flags: list[bool] = []
    completed = 0
    error = None
    last_solution = np.empty(0)
    started = time.perf_counter()

    for loop in range(loops):
        try:
            ocp.update_params(x_init, loop * 0.015)
            solve_started = time.perf_counter()
            solution = ocp.solver_function(*ocp.get_solver_params())
            solve_times.append(time.perf_counter() - solve_started)
            stats = ocp.solver_function.stats()
            params = ocp.opti.value(ocp.opti.p)
            g, lbg, ubg = ocp.g_data(solution, params)
            violation = float(ocp.constr_viol_norm_inf(g, lbg, ubg))
            objective = float(objective_fn(solution, params))
            success = bool(stats.get("success", False))
            status = str(stats.get("return_status"))
            count = _iteration_count(stats, solver)

            violations.append(violation)
            objectives.append(objective)
            iterations.append(-1 if count is None else count)
            statuses.append(status)
            success_flags.append(success)
            last_solution = np.asarray(solution).reshape(-1)
            completed += 1
            if not success:
                break

            ocp.retract_stacked_sol(solution, retract_all=False)
            x_init = np.asarray(
                ocp.dyn.state_integrate()(x_init, ocp.DX_prev[1])
            ).reshape(-1)
        except Exception as exc:  # preserve sequence diagnostics
            error = f"{type(exc).__name__}: {exc}"
            break

    elapsed = time.perf_counter() - started
    all_successful = (
        completed == loops
        and all(success_flags)
        and error is None
        and max(violations, default=float("inf"))
        <= DEFAULT_CONSTRAINT_TOLERANCE
    )
    commit, dirty = _git_metadata()
    backend_version = (
        _conda_package_version("ipopt")
        if solver == "ipopt"
        else _conda_package_version("libfatrop")
    )
    summary = {
        "experiment": "phase_00_baseline_headless_mpc",
        "method": "wb_mpc_original_baseline",
        "scenario": "default_mpc_sequence",
        "seed": seed,
        "solver": solver,
        "solver_version": (
            f"{solver} {backend_version} via CasADi {_package_version('casadi')}"
        ),
        "solver_status": statuses[-1] if statuses else "EXCEPTION",
        "success": all_successful,
        "objective_value": objectives[-1] if objectives else None,
        "iteration_count": int(sum(iterations)) if iterations else None,
        "wall_clock_time_seconds": elapsed,
        "primal_feasibility": max(violations, default=None),
        "maximum_equality_residual": None,
        "maximum_inequality_violation": max(violations, default=None),
        "maximum_joint_limit_violation": None,
        "maximum_torque_limit_violation": None,
        "maximum_friction_constraint_violation": None,
        "end_effector_task_error": None,
        "constraint_metrics_note": (
            "Aggregate per-loop baseline Opti violation; unavailable categories "
            "remain NOT VERIFIED."
        ),
        "error": error,
        "git_commit": commit,
        "git_dirty": dirty,
        "timestamp_utc": dt.datetime.now(dt.UTC).isoformat(),
        "machine": platform.platform(),
        "python_version": platform.python_version(),
        "model": {
            "nq": robot.nq,
            "nv": robot.nv,
            "nj": robot.nj,
            "nf": robot.nf,
            "mass_kg": float(ocp.mass),
            "initialization": "main_equivalent_computeAllTerms_before_make_ocp",
            "initial_force_target": _initial_force_target_diagnostics(ocp),
            "foot_frames": [
                robot.model.frames[index].name for index in robot.foot_frames
            ],
            "arm_ee_frame": robot.model.frames[robot.arm_ee_frame].name,
        },
        "problem": {
            "nodes": nodes,
            "tau_nodes": tau_nodes,
            "decision_variables": int(ocp.opti.nx),
            "constraints": int(ocp.opti.ng),
            "parameters": int(ocp.opti.np),
            "max_iter": max_iter,
            "tolerance": tolerance,
            "requested_loops": loops,
            "completed_loops": completed,
        },
    }
    arrays = {
        "stacked_solution": last_solution,
        "solve_times_seconds": np.asarray(solve_times),
        "constraint_violations": np.asarray(violations),
        "objective_values": np.asarray(objectives),
        "iteration_counts": np.asarray(iterations),
        "solver_statuses": np.asarray(statuses),
        "success_flags": np.asarray(success_flags, dtype=bool),
        "final_state": np.asarray(x_init),
    }
    return summary, arrays


def write_artifacts(
    output_dir: Path,
    summary: dict[str, Any],
    arrays: dict[str, np.ndarray],
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    config = {
        key: summary[key]
        for key in ("scenario", "seed", "solver", "problem")
    }
    residuals = {
        key: summary[key]
        for key in (
            "primal_feasibility",
            "maximum_equality_residual",
            "maximum_inequality_violation",
            "maximum_joint_limit_violation",
            "maximum_torque_limit_violation",
            "maximum_friction_constraint_violation",
            "end_effector_task_error",
            "constraint_metrics_note",
        )
    }

    config_path = output_dir / "config.json"
    residuals_path = output_dir / "residuals.json"
    raw_path = output_dir / "raw_result.npz"
    solver_log_path = output_dir / "solver.log"
    config_path.write_text(json.dumps(config, indent=2, default=_json_scalar))
    residuals_path.write_text(
        json.dumps(residuals, indent=2, default=_json_scalar)
    )
    np.savez_compressed(raw_path, **arrays)
    solver_log_path.write_text(
        json.dumps(
            {
                "solver": summary["solver"],
                "solver_version": summary["solver_version"],
                "solver_status": summary["solver_status"],
                "success": summary["success"],
                "objective_value": summary["objective_value"],
                "iteration_count": summary["iteration_count"],
                "wall_clock_time_seconds": summary["wall_clock_time_seconds"],
                "primal_feasibility": summary["primal_feasibility"],
                "error": summary["error"],
            },
            indent=2,
            default=_json_scalar,
        )
    )

    outputs = []
    for path in (config_path, residuals_path, raw_path, solver_log_path):
        outputs.append(
            {
                "path": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            }
        )
    manifest = dict(summary)
    manifest["config"] = config_path.name
    manifest["outputs"] = outputs
    (output_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2, default=_json_scalar)
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("default", "static"), required=True)
    parser.add_argument("--solver", choices=("fatrop", "ipopt"), required=True)
    parser.add_argument("--nodes", type=int, default=14)
    parser.add_argument("--tau-nodes", type=int, default=3)
    parser.add_argument("--max-iter", type=int)
    parser.add_argument("--tolerance", type=float)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--mpc-loops",
        type=int,
        default=0,
        help="Run this many headless moving-target MPC loops instead of one solve.",
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument(
        "--allow-failure",
        action="store_true",
        help="Return zero after writing an expected failure artifact.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.mpc_loops:
        if args.scenario != "default":
            raise ValueError("--mpc-loops requires --scenario default")
        summary, arrays = run_mpc_sequence(
            solver=args.solver,
            loops=args.mpc_loops,
            nodes=args.nodes,
            tau_nodes=args.tau_nodes,
            max_iter=args.max_iter,
            tolerance=args.tolerance,
            seed=args.seed,
        )
    else:
        summary, arrays = run_smoke(
            scenario=args.scenario,
            solver=args.solver,
            nodes=args.nodes,
            tau_nodes=args.tau_nodes,
            max_iter=args.max_iter,
            tolerance=args.tolerance,
            seed=args.seed,
        )
    if args.output_dir is not None:
        write_artifacts(args.output_dir, summary, arrays)
    print(json.dumps(summary, indent=2, default=_json_scalar))
    accepted = bool(summary["success"]) and (
        summary["primal_feasibility"] is not None
        and summary["primal_feasibility"] <= DEFAULT_CONSTRAINT_TOLERANCE
    )
    return 0 if accepted or args.allow_failure else 2


if __name__ == "__main__":
    raise SystemExit(main())
