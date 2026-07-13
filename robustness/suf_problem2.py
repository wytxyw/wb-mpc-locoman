"""Fixed-trajectory SUF analysis for RoLoMa NLP Problem 2.

The trajectory, nominal contact forces, and nominal actuator torques are input
data.  The only optimized quantities are paper Eqs. (14)'s ``rho`` and scaled
contact-force response ``K_lambda``.  ``K_tau`` is reconstructed with Eq. (17).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import datetime as dt
import hashlib
import json
import platform
from pathlib import Path
import subprocess
import time
from typing import Any, Mapping

import casadi as ca
import numpy as np

from roloma.constraints import bounds_violation, friction_pyramid
from roloma.model import RoLoMaModel
from roloma.problem1 import solver_version
from roloma.transcription import SolverMetadata, TrajectoryResult
from tasks.spec import TaskSpec


@dataclass(frozen=True)
class Problem2AcceptanceThresholds:
    equality: float = 1e-6
    inequality: float = 1e-6
    rho_nonnegative: float = 1e-9

    def __post_init__(self) -> None:
        values = np.asarray(tuple(asdict(self).values()), dtype=float)
        if np.any(~np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("acceptance thresholds must be finite and positive")

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class Problem2Options:
    """Reference-solver and controlled capability options.

    Capability scales exist for declared monotonicity experiments. They never
    change the fixed trajectory arrays and default to the Phase 2 limits.
    """

    solver: str = "ipopt"
    solve_mode: str = "monolithic"
    max_iterations: int = 1000
    tolerance: float = 1e-9
    acceptable_tolerance: float = 1e-7
    print_level: int = 0
    expand: bool = True
    friction_coefficient_scale: float = 1.0
    torque_limit_scale: float = 1.0
    acceptance: Problem2AcceptanceThresholds = field(
        default_factory=Problem2AcceptanceThresholds
    )
    solver_log_path: str | None = None

    def __post_init__(self) -> None:
        if self.solver != "ipopt":
            raise ValueError("Phase 3 supports only the Ipopt reference solver")
        if self.solve_mode not in {"monolithic", "node"}:
            raise ValueError("solve_mode must be 'monolithic' or 'node'")
        if self.max_iterations <= 0:
            raise ValueError("max_iterations must be positive")
        if self.tolerance <= 0.0 or self.acceptable_tolerance <= 0.0:
            raise ValueError("solver tolerances must be positive")
        scales = np.asarray(
            (self.friction_coefficient_scale, self.torque_limit_scale),
            dtype=float,
        )
        if np.any(~np.isfinite(scales)) or np.any(scales <= 0.0):
            raise ValueError("capability scales must be finite and positive")
        if not isinstance(self.acceptance, Problem2AcceptanceThresholds):
            raise ValueError("acceptance must be Problem2AcceptanceThresholds")


@dataclass(frozen=True)
class SufResidualReport:
    primal_feasibility: float
    maximum_equality_residual: float
    maximum_inequality_violation: float
    maximum_base_equilibrium_residual: float
    maximum_k_tau_reconstruction_residual: float
    maximum_torque_robustness_violation: float
    maximum_friction_robustness_violation: float
    maximum_swing_k_lambda_residual: float
    maximum_rho_nonnegative_violation: float
    maximum_nominal_torque_violation: float
    maximum_nominal_friction_violation: float

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class SufResult:
    time: np.ndarray
    rho: np.ndarray
    K_lambda: np.ndarray
    K_tau: np.ndarray
    active_torque_constraint: np.ndarray
    active_friction_constraint: np.ndarray
    minimum_torque_slack: np.ndarray
    minimum_friction_slack: np.ndarray
    solver: SolverMetadata
    residuals: SufResidualReport


@dataclass(frozen=True)
class _NodeMatrices:
    support_jacobian: np.ndarray
    end_effector_jacobian: np.ndarray
    torque_matrix: np.ndarray
    torque_bound: np.ndarray
    friction_rows: tuple[tuple[int, int, np.ndarray, float], ...]


@dataclass(frozen=True)
class SufNodeExpressions:
    """Physical-unit expressions shared by Problems 2 and 3."""

    rho: Any
    K_lambda: Any
    K_tau: Any


def _maximum_absolute(value: np.ndarray) -> float:
    return float(np.max(np.abs(np.asarray(value)), initial=0.0))


def _capabilities(
    model: RoLoMaModel, task: TaskSpec, options: Problem2Options
) -> tuple[np.ndarray, np.ndarray]:
    friction = (
        np.asarray(task.friction_coefficients)
        * options.friction_coefficient_scale
    )
    torque_limit = model.joint_torque_limit * options.torque_limit_scale
    return friction, torque_limit


def _torque_polytope(torque_limit: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    identity = np.eye(torque_limit.size)
    return np.vstack((identity, -identity)), np.concatenate(
        (torque_limit, torque_limit)
    )


def _node_matrices(
    model: RoLoMaModel,
    task: TaskSpec,
    trajectory: TrajectoryResult,
    options: Problem2Options,
    knot: int,
) -> _NodeMatrices:
    friction, torque_limit = _capabilities(model, task, options)
    torque_matrix, torque_bound = _torque_polytope(torque_limit)
    rows: list[tuple[int, int, np.ndarray, float]] = []
    for foot in range(4):
        if not task.contacts.active[knot, foot]:
            continue
        block, bound = friction_pyramid(friction[foot])
        for local_row in range(block.shape[0]):
            row = np.zeros(model.foot_force_dim)
            row[3 * foot : 3 * (foot + 1)] = block[local_row]
            rows.append((foot, local_row, row, float(bound[local_row])))
    return _NodeMatrices(
        support_jacobian=model.support_jacobian_numeric(trajectory.q[knot]),
        end_effector_jacobian=model.end_effector_jacobian_numeric(
            trajectory.q[knot]
        ),
        torque_matrix=torque_matrix,
        torque_bound=torque_bound,
        friction_rows=tuple(rows),
    )


def _validate_fixed_input(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    options: Problem2Options,
) -> None:
    expected = {
        "q": (task.knots, model.nq),
        "v": (task.knots, model.nv),
        "a": (task.segments, model.nv),
        "tau": (task.segments, model.nj),
        "lambda": (task.segments, 4, 3),
        "contact_active": (task.segments, 4),
    }
    actual = {
        "q": np.asarray(trajectory.q).shape,
        "v": np.asarray(trajectory.v).shape,
        "a": np.asarray(trajectory.a).shape,
        "tau": np.asarray(trajectory.tau).shape,
        "lambda": np.asarray(trajectory.contact_forces).shape,
        "contact_active": np.asarray(trajectory.contact_active).shape,
    }
    if actual != expected:
        raise ValueError(f"Fixed trajectory shapes {actual}, expected {expected}")
    if not np.array_equal(trajectory.contact_active, task.contacts.active):
        raise ValueError("Fixed trajectory contact schedule differs from task")
    arrays = (
        trajectory.q,
        trajectory.v,
        trajectory.a,
        trajectory.tau,
        trajectory.contact_forces,
    )
    if any(np.any(~np.isfinite(np.asarray(array))) for array in arrays):
        raise ValueError("Fixed trajectory arrays must be finite")

    _, torque_limit = _capabilities(model, task, options)
    torque_violation = bounds_violation(
        trajectory.tau, -torque_limit, torque_limit
    )
    if torque_violation > options.acceptance.inequality:
        raise ValueError(
            "Fixed nominal torque violates the configured capability: "
            f"{torque_violation:.3e}"
        )
    for knot in range(task.segments):
        matrices = _node_matrices(model, task, trajectory, options, knot)
        nominal_force = trajectory.contact_forces[knot].reshape(-1)
        for foot in range(4):
            if not task.contacts.active[knot, foot] and _maximum_absolute(
                nominal_force[3 * foot : 3 * (foot + 1)]
            ) > options.acceptance.equality:
                raise ValueError("Fixed trajectory has nonzero swing force")
        for _, _, row, bound in matrices.friction_rows:
            if float(row @ nominal_force - bound) > options.acceptance.inequality:
                raise ValueError(
                    "Fixed nominal contact force violates configured friction"
                )


def reconstruct_k_tau(
    support_jacobian: np.ndarray,
    end_effector_jacobian: np.ndarray,
    K_lambda: np.ndarray,
    rho: float,
) -> np.ndarray:
    """Reconstruct paper Eq. (17) without an inverse."""
    support = np.asarray(support_jacobian, dtype=float)
    end_effector = np.asarray(end_effector_jacobian, dtype=float)
    response = np.asarray(K_lambda, dtype=float)
    if support.shape[1] < 7 or end_effector.shape != (3, support.shape[1]):
        raise ValueError("Unexpected support/end-effector Jacobian dimensions")
    if response.shape != (support.shape[0], 3):
        raise ValueError("K_lambda shape is inconsistent with support Jacobian")
    return -support[:, 6:].T @ response - end_effector[:, 6:].T * float(rho)


def add_suf_node_constraints(
    opti: ca.Opti,
    model: RoLoMaModel,
    configuration: Any,
    nominal_tau: Any,
    nominal_contact_forces: Any,
    contact_active: np.ndarray,
    friction_coefficients: np.ndarray,
    torque_limit: np.ndarray,
    rho_scaled: Any,
    K_scaled: Any,
    *,
    enforce_nominal_margins: bool,
) -> SufNodeExpressions:
    """Add paper Eqs. (15)–(19) for one numeric or symbolic node.

    ``rho_scaled`` and ``K_scaled`` are dimensionless solver variables. The
    returned expressions are in physical N/Nm units and are used unchanged by
    both fixed-trajectory Problem 2 and joint Problem 3.
    """
    force_scale = model.mass * 9.81 / 4.0
    torque_limit_value = np.asarray(torque_limit, dtype=float)
    torque_scale = float(np.max(torque_limit_value))
    torque_matrix, torque_bound = _torque_polytope(torque_limit_value)
    active = np.asarray(contact_active, dtype=bool).reshape(4)
    friction = np.asarray(friction_coefficients, dtype=float).reshape(4)

    rho = force_scale * rho_scaled
    K_lambda = force_scale * ca.reshape(
        K_scaled, model.foot_force_dim, 3
    )
    support = model.support_jacobian(configuration)
    end_effector = model.end_effector_jacobian(configuration)

    opti.subject_to(rho_scaled >= 0.0)
    base_equilibrium = (
        support[:, :6].T @ K_lambda
        + end_effector[:, :6].T * rho
    )
    opti.subject_to(base_equilibrium / force_scale == 0.0)
    for foot in range(4):
        if not active[foot]:
            opti.subject_to(
                K_lambda[3 * foot : 3 * (foot + 1), :] == 0.0
            )

    K_tau = (
        -support[:, 6:].T @ K_lambda
        - end_effector[:, 6:].T * rho
    )
    for row, bound in zip(torque_matrix, torque_bound, strict=True):
        margin = bound - ca.DM(row.reshape(1, -1)) @ nominal_tau
        if enforce_nominal_margins:
            opti.subject_to(margin >= 0.0)
        response = ca.DM(row.reshape(1, -1)) @ K_tau
        opti.subject_to(
            ca.sumsqr(response / torque_scale)
            <= (margin / torque_scale) ** 2
        )

    for foot in range(4):
        if not active[foot]:
            continue
        block, bound = friction_pyramid(friction[foot])
        foot_force = nominal_contact_forces[
            3 * foot : 3 * (foot + 1)
        ]
        for row, row_bound in zip(block, bound, strict=True):
            margin = row_bound - ca.DM(row.reshape(1, -1)) @ foot_force
            if enforce_nominal_margins:
                opti.subject_to(margin >= 0.0)
            response = (
                ca.DM(row.reshape(1, -1))
                @ K_lambda[3 * foot : 3 * (foot + 1), :]
            )
            opti.subject_to(
                ca.sumsqr(response / force_scale)
                <= (margin / force_scale) ** 2
            )
    return SufNodeExpressions(
        rho=rho,
        K_lambda=K_lambda,
        K_tau=K_tau,
    )


def _solver_options(options: Problem2Options, log_path: str | None) -> dict[str, Any]:
    values: dict[str, Any] = {
        "expand": options.expand,
        "print_time": False,
        "ipopt.print_level": options.print_level,
        "ipopt.max_iter": options.max_iterations,
        "ipopt.tol": options.tolerance,
        "ipopt.acceptable_tol": options.acceptable_tolerance,
        "ipopt.mu_strategy": "adaptive",
        # Ipopt otherwise relaxes every squared SOC upper bound by 1e-8.
        # Near an active cone that can map to an O(1e-5) violation when the
        # result is checked in the paper's original (unsquared) norm form.
        "ipopt.bound_relax_factor": 0.0,
        "ipopt.constr_viol_tol": min(options.tolerance, 1e-10),
    }
    if log_path is not None:
        values["ipopt.output_file"] = log_path
        values["ipopt.file_print_level"] = max(options.print_level, 3)
    return values


def _solve_core(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    options: Problem2Options,
    knots: tuple[int, ...],
    *,
    log_path: str | None,
) -> tuple[np.ndarray, np.ndarray, SolverMetadata]:
    opti = ca.Opti()
    count = len(knots)
    rho_scaled = opti.variable(1, count)
    K_scaled = opti.variable(model.foot_force_dim * 3, count)
    force_scale = model.mass * 9.81 / 4.0
    friction, torque_limit = _capabilities(model, task, options)
    for column, knot in enumerate(knots):
        add_suf_node_constraints(
            opti,
            model,
            trajectory.q[knot],
            trajectory.tau[knot],
            trajectory.contact_forces[knot].reshape(-1),
            task.contacts.active[knot],
            friction,
            torque_limit,
            rho_scaled[0, column],
            K_scaled[:, column],
            enforce_nominal_margins=False,
        )

    opti.minimize(-ca.sum2(rho_scaled))
    opti.set_initial(rho_scaled, 0.0)
    opti.set_initial(K_scaled, 0.0)
    opti.solver(options.solver, _solver_options(options, log_path))

    started = time.perf_counter()
    error = None
    try:
        solution = opti.solve()
        stats = solution.stats()
        value = solution.value
    except RuntimeError as exception:
        stats = opti.stats()
        value = opti.debug.value
        error = f"{type(exception).__name__}: {exception}"
    elapsed = time.perf_counter() - started

    rho = force_scale * np.asarray(value(rho_scaled)).reshape(-1)
    raw_K = np.asarray(value(K_scaled)).reshape(model.foot_force_dim * 3, count)
    K_lambda = np.empty((count, model.foot_force_dim, 3))
    for column in range(count):
        K_lambda[column] = force_scale * raw_K[:, column].reshape(
            model.foot_force_dim, 3, order="F"
        )
    jacobian = ca.jacobian(opti.g, opti.x)
    metadata = SolverMetadata(
        name=options.solver,
        version=solver_version(),
        status=str(stats.get("return_status", "EXCEPTION" if error else "UNKNOWN")),
        success=bool(stats.get("success", False)) and error is None,
        objective_value=float(np.sum(rho)),
        iteration_count=stats.get("iter_count"),
        wall_clock_time_seconds=elapsed,
        error=error,
        decision_variables=int(opti.nx),
        constraints=int(opti.ng),
        jacobian_nonzeros=int(jacobian.sparsity().nnz()),
    )
    return rho, K_lambda, metadata


def _active_constraints(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    options: Problem2Options,
    K_lambda: np.ndarray,
    K_tau: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    active_tau = np.full(task.segments, -1, dtype=int)
    active_friction = np.full(task.segments, -1, dtype=int)
    torque_slack = np.full(task.segments, np.inf)
    friction_slack = np.full(task.segments, np.inf)
    for knot in range(task.segments):
        matrices = _node_matrices(model, task, trajectory, options, knot)
        torque_values = []
        for row, bound in zip(
            matrices.torque_matrix, matrices.torque_bound, strict=True
        ):
            lhs = float(row @ trajectory.tau[knot] + np.linalg.norm(row @ K_tau[knot]))
            torque_values.append(bound - lhs)
        if torque_values:
            active_tau[knot] = int(np.argmin(torque_values))
            torque_slack[knot] = float(np.min(torque_values))

        force = trajectory.contact_forces[knot].reshape(-1)
        friction_values = []
        friction_indices = []
        for foot, local_row, row, bound in matrices.friction_rows:
            lhs = float(row @ force + np.linalg.norm(row @ K_lambda[knot]))
            friction_values.append(bound - lhs)
            friction_indices.append(5 * foot + local_row)
        if friction_values:
            index = int(np.argmin(friction_values))
            active_friction[knot] = friction_indices[index]
            friction_slack[knot] = float(friction_values[index])
    return active_tau, active_friction, torque_slack, friction_slack


def validate_suf_result(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    result: SufResult,
    options: Problem2Options | None = None,
) -> SufResidualReport:
    """Recompute Eqs. (15)–(19) in their original norm form."""
    options = options or Problem2Options()
    _validate_fixed_input(model, trajectory, task, options)
    expected = {
        "time": (task.segments,),
        "rho": (task.segments,),
        "K_lambda": (task.segments, model.foot_force_dim, 3),
        "K_tau": (task.segments, model.nj, 3),
    }
    actual = {
        "time": np.asarray(result.time).shape,
        "rho": np.asarray(result.rho).shape,
        "K_lambda": np.asarray(result.K_lambda).shape,
        "K_tau": np.asarray(result.K_tau).shape,
    }
    if actual != expected:
        raise ValueError(f"SUF result shapes {actual}, expected {expected}")
    if not np.allclose(result.time, trajectory.time[:-1], atol=0.0, rtol=0.0):
        raise ValueError("SUF time grid differs from fixed control knots")

    rho_violation = float(np.max(np.maximum(-result.rho, 0.0), initial=0.0))
    base_residual = 0.0
    reconstruction_residual = 0.0
    torque_violation = 0.0
    friction_violation = 0.0
    swing_residual = 0.0
    nominal_friction_violation = 0.0
    _, torque_limit = _capabilities(model, task, options)
    nominal_torque_violation = bounds_violation(
        trajectory.tau, -torque_limit, torque_limit
    )
    for knot in range(task.segments):
        matrices = _node_matrices(model, task, trajectory, options, knot)
        base = (
            matrices.support_jacobian[:, :6].T @ result.K_lambda[knot]
            + matrices.end_effector_jacobian[:, :6].T * result.rho[knot]
        )
        base_residual = max(base_residual, _maximum_absolute(base))
        reconstructed = reconstruct_k_tau(
            matrices.support_jacobian,
            matrices.end_effector_jacobian,
            result.K_lambda[knot],
            result.rho[knot],
        )
        reconstruction_residual = max(
            reconstruction_residual,
            _maximum_absolute(reconstructed - result.K_tau[knot]),
        )
        for row, bound in zip(
            matrices.torque_matrix, matrices.torque_bound, strict=True
        ):
            lhs = float(
                row @ trajectory.tau[knot]
                + np.linalg.norm(row @ result.K_tau[knot])
            )
            torque_violation = max(torque_violation, lhs - bound)
        nominal_force = trajectory.contact_forces[knot].reshape(-1)
        for foot in range(4):
            if not task.contacts.active[knot, foot]:
                swing_residual = max(
                    swing_residual,
                    _maximum_absolute(
                        result.K_lambda[knot, 3 * foot : 3 * (foot + 1)]
                    ),
                )
        for _, _, row, bound in matrices.friction_rows:
            nominal_lhs = float(row @ nominal_force)
            nominal_friction_violation = max(
                nominal_friction_violation, nominal_lhs - bound
            )
            robust_lhs = nominal_lhs + float(
                np.linalg.norm(row @ result.K_lambda[knot])
            )
            friction_violation = max(friction_violation, robust_lhs - bound)

    torque_violation = max(torque_violation, 0.0)
    friction_violation = max(friction_violation, 0.0)
    nominal_friction_violation = max(nominal_friction_violation, 0.0)
    maximum_equality = max(
        base_residual, reconstruction_residual, swing_residual
    )
    maximum_inequality = max(
        rho_violation,
        torque_violation,
        friction_violation,
        nominal_torque_violation,
        nominal_friction_violation,
    )
    return SufResidualReport(
        primal_feasibility=max(maximum_equality, maximum_inequality),
        maximum_equality_residual=maximum_equality,
        maximum_inequality_violation=maximum_inequality,
        maximum_base_equilibrium_residual=base_residual,
        maximum_k_tau_reconstruction_residual=reconstruction_residual,
        maximum_torque_robustness_violation=torque_violation,
        maximum_friction_robustness_violation=friction_violation,
        maximum_swing_k_lambda_residual=swing_residual,
        maximum_rho_nonnegative_violation=rho_violation,
        maximum_nominal_torque_violation=nominal_torque_violation,
        maximum_nominal_friction_violation=nominal_friction_violation,
    )


def analyze_suf(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    options: Problem2Options | None = None,
) -> SufResult:
    """Solve paper NLP Problem 2 on fixed Phase 2 control knots."""
    options = options or Problem2Options()
    _validate_fixed_input(model, trajectory, task, options)
    if options.solve_mode == "monolithic":
        rho, K_lambda, metadata = _solve_core(
            model,
            trajectory,
            task,
            options,
            tuple(range(task.segments)),
            log_path=options.solver_log_path,
        )
    else:
        rho_parts = []
        K_parts = []
        metadata_parts = []
        for knot in range(task.segments):
            log_path = None
            if options.solver_log_path is not None:
                path = Path(options.solver_log_path)
                log_path = str(path.with_name(f"{path.stem}_node_{knot}{path.suffix}"))
            node_rho, node_K, node_metadata = _solve_core(
                model,
                trajectory,
                task,
                options,
                (knot,),
                log_path=log_path,
            )
            rho_parts.append(node_rho)
            K_parts.append(node_K)
            metadata_parts.append(node_metadata)
        rho = np.concatenate(rho_parts)
        K_lambda = np.concatenate(K_parts, axis=0)
        success = all(item.success for item in metadata_parts)
        node_status = ";".join(
            f"{index}:{item.status}"
            for index, item in enumerate(metadata_parts)
        )
        metadata = SolverMetadata(
            name=options.solver,
            version=solver_version(),
            status=f"NODE[{node_status}]",
            success=success,
            objective_value=float(np.sum(rho)),
            iteration_count=sum(item.iteration_count or 0 for item in metadata_parts),
            wall_clock_time_seconds=sum(
                item.wall_clock_time_seconds for item in metadata_parts
            ),
            error="; ".join(
                item.error for item in metadata_parts if item.error is not None
            )
            or None,
            decision_variables=sum(item.decision_variables for item in metadata_parts),
            constraints=sum(item.constraints for item in metadata_parts),
            jacobian_nonzeros=sum(item.jacobian_nonzeros for item in metadata_parts),
        )

    return evaluate_suf_solution(
        model,
        trajectory,
        task,
        options,
        rho,
        K_lambda,
        metadata,
    )


def evaluate_suf_solution(
    model: RoLoMaModel,
    trajectory: TrajectoryResult,
    task: TaskSpec,
    options: Problem2Options,
    rho: np.ndarray,
    K_lambda: np.ndarray,
    solver: SolverMetadata,
) -> SufResult:
    """Build shared diagnostics/residuals for fixed or jointly optimized SUF."""
    K_tau = np.empty((task.segments, model.nj, 3))
    for knot in range(task.segments):
        K_tau[knot] = reconstruct_k_tau(
            model.support_jacobian_numeric(trajectory.q[knot]),
            model.end_effector_jacobian_numeric(trajectory.q[knot]),
            K_lambda[knot],
            rho[knot],
        )
    active = _active_constraints(
        model, trajectory, task, options, K_lambda, K_tau
    )
    placeholder = SufResidualReport(*([float("inf")] * 11))
    provisional = SufResult(
        time=np.asarray(trajectory.time[:-1]).copy(),
        rho=rho,
        K_lambda=K_lambda,
        K_tau=K_tau,
        active_torque_constraint=active[0],
        active_friction_constraint=active[1],
        minimum_torque_slack=active[2],
        minimum_friction_slack=active[3],
        solver=solver,
        residuals=placeholder,
    )
    residuals = validate_suf_result(model, trajectory, task, provisional, options)
    return SufResult(**{**provisional.__dict__, "residuals": residuals})


def result_meets_problem2_acceptance(
    result: SufResult, options: Problem2Options
) -> bool:
    thresholds = options.acceptance
    return bool(
        result.solver.success
        and float(np.min(result.rho)) >= -thresholds.rho_nonnegative
        and result.residuals.maximum_equality_residual <= thresholds.equality
        and result.residuals.maximum_inequality_violation <= thresholds.inequality
    )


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


def _write_suf_curve(raw_path: Path, curve_path: Path) -> None:
    import matplotlib.pyplot as plt

    with np.load(raw_path, allow_pickle=False) as arrays:
        time_values = np.asarray(arrays["time"])
        rho_values = np.asarray(arrays["rho"])
    figure, axis = plt.subplots(figsize=(6.4, 3.6))
    axis.plot(time_values, rho_values, marker="o", linewidth=1.5)
    axis.set_xlabel("time [s]")
    axis.set_ylabel("SUF rho [N]")
    axis.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(curve_path, dpi=160)
    plt.close(figure)


def write_suf_artifacts(
    output_dir: Path,
    result: SufResult,
    task: TaskSpec,
    options: Problem2Options,
    *,
    source_config: Mapping[str, Any],
    source_config_path: str,
    input_trajectory_dir: Path,
) -> None:
    """Write fixed-input hashes, raw SUF arrays, residuals, log, and curve."""
    output_dir.mkdir(parents=True, exist_ok=True)
    config_path = output_dir / "config.json"
    residuals_path = output_dir / "residuals.json"
    raw_path = output_dir / "raw_result.npz"
    solver_log_path = output_dir / "solver.log"
    curve_path = output_dir / "suf_curve.png"
    input_raw_path = Path(input_trajectory_dir) / "raw_result.npz"
    input_hash_before = _file_sha256(input_raw_path)
    fixed_trajectory_residuals = json.loads(
        (Path(input_trajectory_dir) / "residuals.json").read_text()
    )
    if "trajectory" in fixed_trajectory_residuals:
        fixed_trajectory_residuals = fixed_trajectory_residuals["trajectory"]

    _write_json(config_path, source_config)
    _write_json(residuals_path, result.residuals.to_dict())
    np.savez_compressed(
        raw_path,
        time=result.time,
        rho=result.rho,
        K_lambda=result.K_lambda,
        K_tau=result.K_tau,
        active_torque_constraint=result.active_torque_constraint,
        active_friction_constraint=result.active_friction_constraint,
        minimum_torque_slack=result.minimum_torque_slack,
        minimum_friction_slack=result.minimum_friction_slack,
    )
    if not solver_log_path.exists():
        _write_json(solver_log_path, result.solver.to_dict())
    _write_suf_curve(raw_path, curve_path)
    input_hash_after = _file_sha256(input_raw_path)
    if input_hash_after != input_hash_before:
        raise RuntimeError("Fixed Phase 2 input trajectory changed during analysis")

    outputs = [
        {"path": path.name, "sha256": _file_sha256(path)}
        for path in (
            config_path,
            residuals_path,
            raw_path,
            solver_log_path,
            curve_path,
        )
    ]
    commit, dirty = _git_metadata()
    manifest = {
        "git_commit": commit,
        "git_dirty": dirty,
        "experiment": str(source_config.get("name", task.name)),
        "method": "roloma_nlp_problem_2_fixed_trajectory_suf",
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
        "accepted": result_meets_problem2_acceptance(result, options),
        "objective_value": result.solver.objective_value,
        "iteration_count": result.solver.iteration_count,
        "wall_clock_time_seconds": result.solver.wall_clock_time_seconds,
        "solver_error": result.solver.error,
        "solver_options": {
            "solve_mode": options.solve_mode,
            "max_iterations": options.max_iterations,
            "tolerance": options.tolerance,
            "acceptable_tolerance": options.acceptable_tolerance,
            "friction_coefficient_scale": options.friction_coefficient_scale,
            "torque_limit_scale": options.torque_limit_scale,
        },
        "acceptance_thresholds": options.acceptance.to_dict(),
        "problem": {
            "control_knots": task.segments,
            "decision_variables": result.solver.decision_variables,
            "constraints": result.solver.constraints,
            "jacobian_nonzeros": result.solver.jacobian_nonzeros,
        },
        "rho_minimum": float(np.min(result.rho)),
        "rho_maximum": float(np.max(result.rho)),
        "rho_mean": float(np.mean(result.rho)),
        "input_trajectory_dir": str(input_trajectory_dir),
        "input_trajectory_sha256_before": input_hash_before,
        "input_trajectory_sha256_after": input_hash_after,
        "fixed_trajectory_maximum_joint_limit_violation": fixed_trajectory_residuals[
            "maximum_joint_limit_violation"
        ],
        "fixed_trajectory_maximum_torque_limit_violation": fixed_trajectory_residuals[
            "maximum_torque_limit_violation"
        ],
        "fixed_trajectory_maximum_friction_constraint_violation": fixed_trajectory_residuals[
            "maximum_friction_constraint_violation"
        ],
        "fixed_trajectory_end_effector_position_error": fixed_trajectory_residuals[
            "end_effector_position_error"
        ],
        "fixed_trajectory_end_effector_orientation_error": fixed_trajectory_residuals[
            "end_effector_orientation_error"
        ],
        **result.residuals.to_dict(),
        "random_seed": task.seed,
        "configuration_file": source_config_path,
        "outputs": outputs,
    }
    _write_json(output_dir / "manifest.json", manifest)


def load_suf_artifacts(output_dir: Path) -> SufResult:
    output_dir = Path(output_dir)
    manifest = json.loads((output_dir / "manifest.json").read_text())
    expected_files = {
        "config.json",
        "residuals.json",
        "raw_result.npz",
        "solver.log",
        "suf_curve.png",
    }
    recorded = {item["path"] for item in manifest.get("outputs", [])}
    if recorded != expected_files:
        raise ValueError(f"Artifact manifest files {recorded}, expected {expected_files}")
    for item in manifest["outputs"]:
        relative = Path(item["path"])
        if relative.name != item["path"]:
            raise ValueError(f"Unsafe artifact path: {item['path']}")
        if _file_sha256(output_dir / relative) != item["sha256"]:
            raise ValueError(f"Artifact hash mismatch: {relative}")
    residual_values = json.loads((output_dir / "residuals.json").read_text())
    residuals = SufResidualReport(**residual_values)
    for key, value in residual_values.items():
        if manifest.get(key) != value:
            raise ValueError(f"Manifest/residual mismatch for {key}")
    with np.load(output_dir / "raw_result.npz", allow_pickle=False) as arrays:
        raw = {name: np.array(arrays[name], copy=True) for name in arrays.files}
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
    return SufResult(
        time=raw["time"],
        rho=raw["rho"],
        K_lambda=raw["K_lambda"],
        K_tau=raw["K_tau"],
        active_torque_constraint=raw["active_torque_constraint"].astype(int),
        active_friction_constraint=raw["active_friction_constraint"].astype(int),
        minimum_torque_slack=raw["minimum_torque_slack"],
        minimum_friction_slack=raw["minimum_friction_slack"],
        solver=solver,
        residuals=residuals,
    )


__all__ = [
    "Problem2AcceptanceThresholds",
    "Problem2Options",
    "SufResidualReport",
    "SufResult",
    "SufNodeExpressions",
    "add_suf_node_constraints",
    "analyze_suf",
    "evaluate_suf_solution",
    "load_suf_artifacts",
    "reconstruct_k_tau",
    "result_meets_problem2_acceptance",
    "validate_suf_result",
    "write_suf_artifacts",
]
