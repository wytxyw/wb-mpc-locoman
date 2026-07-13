"""Joint feasible and SUF-aware trajectory optimization (NLP Problem 3)."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field, replace
import datetime as dt
import hashlib
import json
import platform
from pathlib import Path
import subprocess
from typing import Any, Mapping

import casadi as ca
import numpy as np

from robustness.suf_problem2 import (
    Problem2AcceptanceThresholds,
    Problem2Options,
    SufResult,
    add_suf_node_constraints,
    analyze_suf,
    evaluate_suf_solution,
    result_meets_problem2_acceptance,
)
from roloma.model import RoLoMaModel
from roloma.problem1 import result_meets_problem1_acceptance, solver_version
from roloma.transcription import (
    Problem1Options,
    Problem1Transcription,
    TrajectoryResult,
    regularization_expressions,
)
from tasks.spec import TaskSpec


@dataclass(frozen=True)
class Problem3ObjectiveWeights:
    suf_weight: float = 1.0
    torque_regularization_weight: float = 0.0
    contact_force_regularization_weight: float = 0.0

    def __post_init__(self) -> None:
        values = np.asarray(tuple(asdict(self).values()), dtype=float)
        if np.any(~np.isfinite(values)) or np.any(values < 0.0):
            raise ValueError("Problem 3 objective weights must be nonnegative")
        if np.all(values == 0.0):
            raise ValueError("At least one Problem 3 objective weight is required")

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class Problem3AcceptanceThresholds:
    joint_independent_rho: float = 1e-4
    nonworse_sum_rho: float = 1e-4
    improvement_fraction: float = 0.01
    deterministic_repeat: float = 1e-6

    def __post_init__(self) -> None:
        values = np.asarray(tuple(asdict(self).values()), dtype=float)
        if np.any(~np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("Problem 3 comparison thresholds must be positive")

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class Problem3Options:
    solver: str = "ipopt"
    max_iterations: int = 2000
    tolerance: float = 1e-8
    acceptable_tolerance: float = 1e-6
    print_level: int = 0
    expand: bool = True
    objective: Problem3ObjectiveWeights = field(
        default_factory=Problem3ObjectiveWeights
    )
    suf_acceptance: Problem2AcceptanceThresholds = field(
        default_factory=Problem2AcceptanceThresholds
    )
    comparison: Problem3AcceptanceThresholds = field(
        default_factory=Problem3AcceptanceThresholds
    )
    solver_log_path: str | None = None

    def __post_init__(self) -> None:
        if self.solver != "ipopt":
            raise ValueError("Phase 4 supports only the Ipopt reference solver")
        if self.max_iterations <= 0:
            raise ValueError("max_iterations must be positive")
        if self.tolerance <= 0.0 or self.acceptable_tolerance <= 0.0:
            raise ValueError("solver tolerances must be positive")
        if not isinstance(self.objective, Problem3ObjectiveWeights):
            raise ValueError("objective must be Problem3ObjectiveWeights")
        if not isinstance(self.suf_acceptance, Problem2AcceptanceThresholds):
            raise ValueError("suf_acceptance has the wrong type")
        if not isinstance(self.comparison, Problem3AcceptanceThresholds):
            raise ValueError("comparison has the wrong type")


@dataclass(frozen=True)
class Problem3ObjectiveContributions:
    raw_sum_rho_newtons: float
    raw_suf_normalized: float
    raw_torque_regularization: float
    raw_contact_force_regularization: float
    weighted_suf: float
    weighted_torque_regularization: float
    weighted_contact_force_regularization: float
    total: float

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class RobustTrajectoryResult:
    trajectory: TrajectoryResult
    suf: SufResult
    objective: Problem3ObjectiveContributions


def problem2_options_from_problem3(
    options: Problem3Options, *, solver_log_path: str | None = None
) -> Problem2Options:
    return Problem2Options(
        max_iterations=options.max_iterations,
        tolerance=options.tolerance,
        acceptable_tolerance=options.acceptable_tolerance,
        print_level=options.print_level,
        expand=options.expand,
        acceptance=options.suf_acceptance,
        solver_log_path=solver_log_path,
    )


def _objective_contributions(
    model: RoLoMaModel,
    task: TaskSpec,
    trajectory: TrajectoryResult,
    suf: SufResult,
    weights: Problem3ObjectiveWeights,
) -> Problem3ObjectiveContributions:
    raw_torque_expression, raw_contact_expression = regularization_expressions(
        model,
        task,
        ca.DM(trajectory.tau.T),
        ca.DM(
            trajectory.contact_forces.reshape(
                task.segments, model.foot_force_dim
            ).T
        ),
    )
    raw_torque = float(raw_torque_expression)
    raw_contact = float(raw_contact_expression)
    force_scale = model.mass * 9.81 / 4.0
    raw_suf_normalized = float(np.sum(suf.rho) / force_scale)
    weighted_suf = -weights.suf_weight * raw_suf_normalized
    weighted_torque = weights.torque_regularization_weight * raw_torque
    weighted_contact = (
        weights.contact_force_regularization_weight * raw_contact
    )
    return Problem3ObjectiveContributions(
        raw_sum_rho_newtons=float(np.sum(suf.rho)),
        raw_suf_normalized=raw_suf_normalized,
        raw_torque_regularization=raw_torque,
        raw_contact_force_regularization=raw_contact,
        weighted_suf=weighted_suf,
        weighted_torque_regularization=weighted_torque,
        weighted_contact_force_regularization=weighted_contact,
        total=weighted_suf + weighted_torque + weighted_contact,
    )


class Problem3Transcription:
    """Composition of the tested Problem 1 and Problem 2 transcriptions."""

    def __init__(
        self,
        model: RoLoMaModel,
        task: TaskSpec,
        problem1_options: Problem1Options,
        options: Problem3Options | None = None,
        *,
        warm_start: TrajectoryResult | None = None,
        warm_start_suf: SufResult | None = None,
    ):
        self.model = model
        self.task = task
        self.options = options or Problem3Options()
        self.problem1_options = replace(
            problem1_options,
            max_iterations=self.options.max_iterations,
            tolerance=self.options.tolerance,
            acceptable_tolerance=self.options.acceptable_tolerance,
            print_level=self.options.print_level,
            expand=self.options.expand,
            solver_log_path=self.options.solver_log_path,
        )
        self.problem1 = Problem1Transcription(
            model, task, self.problem1_options
        )
        self.opti = self.problem1.opti
        self.rho_scaled = self.opti.variable(1, task.segments)
        self.K_scaled = self.opti.variable(
            model.foot_force_dim * 3, task.segments
        )
        self.node_expressions = []
        for knot in range(task.segments):
            self.node_expressions.append(
                add_suf_node_constraints(
                    self.opti,
                    model,
                    self.problem1.q[:, knot],
                    self.problem1.tau[:, knot],
                    self.problem1.contact_forces[:, knot],
                    task.contacts.active[knot],
                    task.friction_coefficients,
                    model.joint_torque_limit,
                    self.rho_scaled[0, knot],
                    self.K_scaled[:, knot],
                    # Problem 1 already supplies the identical nominal torque
                    # and friction inequalities on these variables.
                    enforce_nominal_margins=False,
                )
            )
        self._build_objective()
        self._set_warm_start(warm_start, warm_start_suf)
        self._configure_solver()

    @property
    def dimensions(self) -> dict[str, int]:
        return self.problem1.dimensions

    def _build_objective(self) -> None:
        weights = self.options.objective
        self.suf_objective_expression = -weights.suf_weight * ca.sum2(
            self.rho_scaled
        )
        self.torque_objective_expression = (
            weights.torque_regularization_weight
            * self.problem1.torque_regularization_expression
        )
        self.contact_objective_expression = (
            weights.contact_force_regularization_weight
            * self.problem1.contact_force_regularization_expression
        )
        self.total_objective_expression = (
            self.suf_objective_expression
            + self.torque_objective_expression
            + self.contact_objective_expression
        )
        self.opti.minimize(self.total_objective_expression)

    def _set_warm_start(
        self,
        trajectory: TrajectoryResult | None,
        suf: SufResult | None,
    ) -> None:
        if trajectory is not None:
            self.opti.set_initial(self.problem1.q, trajectory.q.T)
            self.opti.set_initial(self.problem1.v, trajectory.v.T)
            self.opti.set_initial(self.problem1.a, trajectory.a.T)
            self.opti.set_initial(self.problem1.tau, trajectory.tau.T)
            force_values = trajectory.contact_forces.reshape(
                self.task.segments, self.model.foot_force_dim
            ).T
            self.opti.set_initial(
                self.problem1.contact_forces, force_values
            )
        if suf is None:
            self.opti.set_initial(self.rho_scaled, 0.0)
            self.opti.set_initial(self.K_scaled, 0.0)
            return
        force_scale = self.model.mass * 9.81 / 4.0
        self.opti.set_initial(self.rho_scaled, (suf.rho / force_scale).reshape(1, -1))
        K_values = np.empty(
            (self.model.foot_force_dim * 3, self.task.segments)
        )
        for knot in range(self.task.segments):
            K_values[:, knot] = (suf.K_lambda[knot] / force_scale).reshape(
                -1, order="F"
            )
        self.opti.set_initial(self.K_scaled, K_values)

    def _configure_solver(self) -> None:
        solver_options = self.problem1.solver_options()
        solver_options["ipopt.bound_relax_factor"] = 0.0
        solver_options["ipopt.constr_viol_tol"] = min(
            self.options.tolerance, 1e-10
        )
        self.opti.solver(self.options.solver, solver_options)

    def solve(self) -> RobustTrajectoryResult:
        value, solver = self.problem1.solve_values(
            solver_version=solver_version()
        )
        trajectory = self.problem1.trajectory_from_values(value, solver)
        force_scale = self.model.mass * 9.81 / 4.0
        rho = force_scale * np.asarray(value(self.rho_scaled)).reshape(-1)
        raw_K = np.asarray(value(self.K_scaled)).reshape(
            self.model.foot_force_dim * 3, self.task.segments
        )
        K_lambda = np.empty(
            (self.task.segments, self.model.foot_force_dim, 3)
        )
        for knot in range(self.task.segments):
            K_lambda[knot] = force_scale * raw_K[:, knot].reshape(
                self.model.foot_force_dim, 3, order="F"
            )
        suf = evaluate_suf_solution(
            self.model,
            trajectory,
            self.task,
            problem2_options_from_problem3(self.options),
            rho,
            K_lambda,
            solver,
        )
        objective = _objective_contributions(
            self.model,
            self.task,
            trajectory,
            suf,
            self.options.objective,
        )
        return RobustTrajectoryResult(
            trajectory=trajectory,
            suf=suf,
            objective=objective,
        )


def solve_problem3(
    model: RoLoMaModel,
    task: TaskSpec,
    problem1_options: Problem1Options,
    options: Problem3Options | None = None,
    *,
    warm_start: TrajectoryResult | None = None,
    warm_start_suf: SufResult | None = None,
    fixed_trajectory: TrajectoryResult | None = None,
) -> RobustTrajectoryResult:
    if fixed_trajectory is not None:
        # With all Problem 1 quantities fixed as data, the union in Eq. (21)
        # contains exactly the tested Problem 2 robust subproblem. Solving that
        # subproblem directly avoids adding redundant fixing equalities to an
        # already equality-determined direct transcription.
        suf = analyze_suf(
            model,
            fixed_trajectory,
            task,
            problem2_options_from_problem3(options or Problem3Options()),
        )
        resolved_options = options or Problem3Options()
        return RobustTrajectoryResult(
            trajectory=fixed_trajectory,
            suf=suf,
            objective=_objective_contributions(
                model,
                task,
                fixed_trajectory,
                suf,
                resolved_options.objective,
            ),
        )
    transcription = Problem3Transcription(
        model,
        task,
        problem1_options,
        options,
        warm_start=warm_start,
        warm_start_suf=warm_start_suf,
    )
    return transcription.solve()


def result_meets_problem3_acceptance(
    result: RobustTrajectoryResult,
    problem1_options: Problem1Options,
    options: Problem3Options,
) -> bool:
    return bool(
        result_meets_problem1_acceptance(
            result.trajectory, problem1_options
        )
        and result_meets_problem2_acceptance(
            result.suf, problem2_options_from_problem3(options)
        )
    )


def _trajectory_metrics(
    model: RoLoMaModel, trajectory: TrajectoryResult
) -> dict[str, Any]:
    tau = np.asarray(trajectory.tau)
    forces = np.asarray(trajectory.contact_forces)
    force_norms = np.linalg.norm(forces, axis=2)
    return {
        "torque_rms_nm": float(np.sqrt(np.mean(tau**2))),
        "torque_max_abs_nm": float(np.max(np.abs(tau))),
        "torque_max_limit_fraction": float(
            np.max(np.abs(tau) / model.joint_torque_limit)
        ),
        "contact_force_component_rms_n": float(
            np.sqrt(np.mean(forces**2))
        ),
        "contact_force_max_norm_n": float(np.max(force_norms)),
        "contact_force_mean_norm_per_foot_n": np.mean(
            force_norms, axis=0
        ).tolist(),
    }


def compare_problem1_and_problem3(
    model: RoLoMaModel,
    task: TaskSpec,
    problem1: TrajectoryResult,
    problem1_suf: SufResult,
    problem3: RobustTrajectoryResult,
    problem3_independent_suf: SufResult,
    problem1_options: Problem1Options,
    problem3_options: Problem3Options,
    problem3_repeat: RobustTrajectoryResult | None = None,
) -> dict[str, Any]:
    """Return the predefined, unfiltered Phase 4 comparison."""
    p1_torque_raw, p1_contact_raw = regularization_expressions(
        model,
        task,
        ca.DM(problem1.tau.T),
        ca.DM(
            problem1.contact_forces.reshape(
                task.segments, model.foot_force_dim
            ).T
        ),
    )
    p1_torque_value = float(p1_torque_raw)
    p1_contact_value = float(p1_contact_raw)
    p1_total = (
        problem1_options.regularization.torque_weight * p1_torque_value
        + problem1_options.regularization.contact_force_weight
        * p1_contact_value
    )

    p1_sum = float(np.sum(problem1_suf.rho))
    p3_sum = float(np.sum(problem3_independent_suf.rho))
    improvement_fraction = (p3_sum - p1_sum) / p1_sum
    joint_independent_difference = float(
        np.max(
            np.abs(
                problem3.suf.rho - problem3_independent_suf.rho
            )
        )
    )
    p1_feasible = result_meets_problem1_acceptance(
        problem1, problem1_options
    )
    p3_feasible = result_meets_problem1_acceptance(
        problem3.trajectory, problem1_options
    )
    p2_options = problem2_options_from_problem3(problem3_options)
    p1_suf_accepted = result_meets_problem2_acceptance(
        problem1_suf, p2_options
    )
    p3_joint_accepted = result_meets_problem2_acceptance(
        problem3.suf, p2_options
    )
    p3_independent_accepted = result_meets_problem2_acceptance(
        problem3_independent_suf, p2_options
    )
    joint_independent_passed = (
        joint_independent_difference
        <= problem3_options.comparison.joint_independent_rho
    )
    nonworse_passed = (
        p3_sum
        >= p1_sum - problem3_options.comparison.nonworse_sum_rho
    )
    improvement_passed = (
        improvement_fraction
        >= problem3_options.comparison.improvement_fraction
    )
    repeat_metrics: dict[str, Any]
    if problem3_repeat is None:
        repeat_passed = None
        repeat_metrics = {"evaluated": False}
    else:
        repeat_configuration_differences = np.vstack(
            [
                model.difference_numeric(q1, q2)
                for q1, q2 in zip(
                    problem3.trajectory.q,
                    problem3_repeat.trajectory.q,
                    strict=True,
                )
            ]
        )
        repeat_values = {
            "configuration_tangent": float(
                np.max(np.abs(repeat_configuration_differences))
            ),
            "velocity": float(
                np.max(
                    np.abs(
                        problem3.trajectory.v
                        - problem3_repeat.trajectory.v
                    )
                )
            ),
            "acceleration": float(
                np.max(
                    np.abs(
                        problem3.trajectory.a
                        - problem3_repeat.trajectory.a
                    )
                )
            ),
            "torque": float(
                np.max(
                    np.abs(
                        problem3.trajectory.tau
                        - problem3_repeat.trajectory.tau
                    )
                )
            ),
            "contact_force": float(
                np.max(
                    np.abs(
                        problem3.trajectory.contact_forces
                        - problem3_repeat.trajectory.contact_forces
                    )
                )
            ),
            "rho": float(
                np.max(np.abs(problem3.suf.rho - problem3_repeat.suf.rho))
            ),
            "K_lambda": float(
                np.max(
                    np.abs(
                        problem3.suf.K_lambda
                        - problem3_repeat.suf.K_lambda
                    )
                )
            ),
        }
        repeat_maximum = max(repeat_values.values())
        repeat_passed = bool(
            result_meets_problem3_acceptance(
                problem3_repeat, problem1_options, problem3_options
            )
            and repeat_maximum
            <= problem3_options.comparison.deterministic_repeat
        )
        repeat_metrics = {
            "evaluated": True,
            "maximum_absolute_difference": repeat_maximum,
            "component_maximum_absolute_differences": repeat_values,
            "repeat_solver": problem3_repeat.trajectory.solver.to_dict(),
        }
    correctness_passed = all(
        (
            p1_feasible,
            p3_feasible,
            p1_suf_accepted,
            p3_joint_accepted,
            p3_independent_accepted,
            joint_independent_passed,
            nonworse_passed,
            repeat_passed is not False,
        )
    )
    if not correctness_passed:
        phase_status = "BLOCKED"
    elif improvement_passed:
        phase_status = "VERIFIED"
    else:
        phase_status = "PARTIALLY VERIFIED"

    tangent_differences = np.vstack(
        [
            model.difference_numeric(q1, q3)
            for q1, q3 in zip(
                problem1.q,
                problem3.trajectory.q,
                strict=True,
            )
        ]
    )
    return {
        "phase_status": phase_status,
        "correctness_and_nonworse_passed": correctness_passed,
        "strong_improvement_supported": improvement_passed,
        "gates": {
            "problem1_feasible": p1_feasible,
            "problem3_feasible": p3_feasible,
            "problem1_suf_accepted": p1_suf_accepted,
            "problem3_joint_suf_accepted": p3_joint_accepted,
            "problem3_independent_suf_accepted": p3_independent_accepted,
            "joint_independent_passed": joint_independent_passed,
            "nonworse_sum_rho_passed": nonworse_passed,
            "improvement_fraction_passed": improvement_passed,
            "deterministic_repeat_passed": repeat_passed,
        },
        "thresholds": problem3_options.comparison.to_dict(),
        "robustness": {
            "problem1_independent_rho_n": problem1_suf.rho.tolist(),
            "problem3_joint_rho_n": problem3.suf.rho.tolist(),
            "problem3_independent_rho_n": problem3_independent_suf.rho.tolist(),
            "problem1_sum_rho_n": p1_sum,
            "problem3_joint_sum_rho_n": float(np.sum(problem3.suf.rho)),
            "problem3_independent_sum_rho_n": p3_sum,
            "problem1_minimum_rho_n": float(np.min(problem1_suf.rho)),
            "problem3_minimum_rho_n": float(
                np.min(problem3_independent_suf.rho)
            ),
            "problem1_mean_rho_n": float(np.mean(problem1_suf.rho)),
            "problem3_mean_rho_n": float(
                np.mean(problem3_independent_suf.rho)
            ),
            "improvement_fraction": improvement_fraction,
            "improvement_percent": 100.0 * improvement_fraction,
            "joint_independent_max_abs_difference_n": (
                joint_independent_difference
            ),
        },
        "task_and_constraint_residuals": {
            "problem1": problem1.residuals.to_dict(),
            "problem3": problem3.trajectory.residuals.to_dict(),
            "problem1_suf": problem1_suf.residuals.to_dict(),
            "problem3_joint_suf": problem3.suf.residuals.to_dict(),
            "problem3_independent_suf": (
                problem3_independent_suf.residuals.to_dict()
            ),
        },
        "trajectory_metrics": {
            "problem1": _trajectory_metrics(model, problem1),
            "problem3": _trajectory_metrics(model, problem3.trajectory),
            "maximum_configuration_tangent_difference": float(
                np.max(np.abs(tangent_differences))
            ),
            "maximum_velocity_difference": float(
                np.max(np.abs(problem3.trajectory.v - problem1.v))
            ),
            "maximum_acceleration_difference": float(
                np.max(np.abs(problem3.trajectory.a - problem1.a))
            ),
            "maximum_torque_difference_nm": float(
                np.max(np.abs(problem3.trajectory.tau - problem1.tau))
            ),
            "maximum_contact_force_difference_n": float(
                np.max(
                    np.abs(
                        problem3.trajectory.contact_forces
                        - problem1.contact_forces
                    )
                )
            ),
        },
        "deterministic_repeat": repeat_metrics,
        "objective_contributions": {
            "problem1": {
                "raw_torque_regularization": p1_torque_value,
                "raw_contact_force_regularization": p1_contact_value,
                "weighted_torque_regularization": (
                    problem1_options.regularization.torque_weight
                    * p1_torque_value
                ),
                "weighted_contact_force_regularization": (
                    problem1_options.regularization.contact_force_weight
                    * p1_contact_value
                ),
                "total": p1_total,
            },
            "problem3": problem3.objective.to_dict(),
        },
        "solver": {
            "problem1": problem1.solver.to_dict(),
            "problem3": problem3.trajectory.solver.to_dict(),
            "problem1_independent_suf": problem1_suf.solver.to_dict(),
            "problem3_independent_suf": (
                problem3_independent_suf.solver.to_dict()
            ),
        },
    }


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


def _write_curve(raw_path: Path, curve_path: Path) -> None:
    import matplotlib.pyplot as plt

    with np.load(raw_path, allow_pickle=False) as arrays:
        time_values = np.asarray(arrays["suf_time"])
        rho_values = np.asarray(arrays["rho"])
    figure, axis = plt.subplots(figsize=(6.4, 3.6))
    axis.plot(time_values, rho_values, marker="o", linewidth=1.5)
    axis.set_xlabel("time [s]")
    axis.set_ylabel("joint NLP3 rho [N]")
    axis.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(curve_path, dpi=160)
    plt.close(figure)


def write_problem3_artifacts(
    output_dir: Path,
    result: RobustTrajectoryResult,
    task: TaskSpec,
    problem1_options: Problem1Options,
    options: Problem3Options,
    *,
    source_config: Mapping[str, Any],
    source_config_path: str,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    config_path = output_dir / "config.json"
    residuals_path = output_dir / "residuals.json"
    objective_path = output_dir / "objective_contributions.json"
    raw_path = output_dir / "raw_result.npz"
    solver_log_path = output_dir / "solver.log"
    curve_path = output_dir / "suf_curve.png"

    _write_json(config_path, source_config)
    _write_json(
        residuals_path,
        {
            "trajectory": result.trajectory.residuals.to_dict(),
            "suf": result.suf.residuals.to_dict(),
        },
    )
    _write_json(objective_path, result.objective.to_dict())
    np.savez_compressed(
        raw_path,
        time=result.trajectory.time,
        q=result.trajectory.q,
        v=result.trajectory.v,
        a=result.trajectory.a,
        tau=result.trajectory.tau,
        **{"lambda": result.trajectory.contact_forces},
        contact_active=result.trajectory.contact_active,
        foot_targets=result.trajectory.foot_targets,
        suf_time=result.suf.time,
        rho=result.suf.rho,
        K_lambda=result.suf.K_lambda,
        K_tau=result.suf.K_tau,
        active_torque_constraint=result.suf.active_torque_constraint,
        active_friction_constraint=result.suf.active_friction_constraint,
        minimum_torque_slack=result.suf.minimum_torque_slack,
        minimum_friction_slack=result.suf.minimum_friction_slack,
    )
    if not solver_log_path.exists():
        _write_json(solver_log_path, result.trajectory.solver.to_dict())
    _write_curve(raw_path, curve_path)
    output_paths = (
        config_path,
        residuals_path,
        objective_path,
        raw_path,
        solver_log_path,
        curve_path,
    )
    outputs = [
        {"path": path.name, "sha256": _file_sha256(path)}
        for path in output_paths
    ]
    commit, dirty = _git_metadata()
    trajectory_residuals = result.trajectory.residuals.to_dict()
    suf_residuals = result.suf.residuals.to_dict()
    manifest = {
        "git_commit": commit,
        "git_dirty": dirty,
        "experiment": str(source_config.get("name", task.name)),
        "method": "roloma_nlp_problem_3_joint_suf_trajectory_optimization",
        "config": config_path.name,
        "source_config": source_config_path,
        "seed": task.seed,
        "timestamp_utc": dt.datetime.now(dt.UTC).isoformat(),
        "machine": platform.platform(),
        "python_version": platform.python_version(),
        "solver": result.trajectory.solver.name,
        "solver_version": result.trajectory.solver.version,
        "solver_status": result.trajectory.solver.status,
        "success": result.trajectory.solver.success,
        "accepted": result_meets_problem3_acceptance(
            result, problem1_options, options
        ),
        "objective_value": result.trajectory.solver.objective_value,
        "objective_weights": options.objective.to_dict(),
        "objective_contributions": result.objective.to_dict(),
        "iteration_count": result.trajectory.solver.iteration_count,
        "wall_clock_time_seconds": result.trajectory.solver.wall_clock_time_seconds,
        "solver_error": result.trajectory.solver.error,
        "acceptance_thresholds": {
            "trajectory": problem1_options.acceptance.to_dict(),
            "suf": options.suf_acceptance.to_dict(),
            "comparison": options.comparison.to_dict(),
        },
        "problem": {
            "duration": task.duration,
            "segments": task.segments,
            "knots": task.knots,
            "decision_variables": result.trajectory.solver.decision_variables,
            "constraints": result.trajectory.solver.constraints,
            "jacobian_nonzeros": result.trajectory.solver.jacobian_nonzeros,
        },
        "rho_minimum": float(np.min(result.suf.rho)),
        "rho_maximum": float(np.max(result.suf.rho)),
        "rho_mean": float(np.mean(result.suf.rho)),
        "rho_sum": float(np.sum(result.suf.rho)),
        "trajectory_residuals": trajectory_residuals,
        "suf_residuals": suf_residuals,
        "random_seed": task.seed,
        "configuration_file": source_config_path,
        "outputs": outputs,
    }
    _write_json(output_dir / "manifest.json", manifest)


__all__ = [
    "Problem3AcceptanceThresholds",
    "Problem3ObjectiveContributions",
    "Problem3ObjectiveWeights",
    "Problem3Options",
    "Problem3Transcription",
    "RobustTrajectoryResult",
    "compare_problem1_and_problem3",
    "problem2_options_from_problem3",
    "result_meets_problem3_acceptance",
    "solve_problem3",
    "write_problem3_artifacts",
]
