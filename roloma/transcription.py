"""Inverse-dynamics direct transcription for RoLoMa NLP Problem 1.

This module contains the mathematical transcription and the independent
post-solve residual evaluator.  It intentionally does not import or modify
the repository's online MPC formulations.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import time
from typing import Any

import casadi as ca
import numpy as np
import pinocchio as pin

from roloma.constraints import (
    bounds_violation,
    friction_pyramid,
    friction_violation,
)
from roloma.model import RoLoMaModel
from tasks.spec import TaskSpec


@dataclass(frozen=True)
class Problem1Regularization:
    """Dimensionless Problem 1 objective weights.

    Torque is normalized by the per-joint effort limit and contact force by
    one quarter of robot weight before these weights are applied.
    """

    torque_weight: float = 1.0
    contact_force_weight: float = 1.0

    def __post_init__(self):
        values = np.asarray(
            (self.torque_weight, self.contact_force_weight), dtype=float
        )
        if np.any(~np.isfinite(values)) or np.any(values < 0.0):
            raise ValueError(
                "regularization weights must be finite and nonnegative"
            )

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class Problem1AcceptanceThresholds:
    """Configured numerical gates used by the runner and replay checker."""

    equality: float = 1e-6
    inequality: float = 1e-6
    stance_position: float = 1e-5
    end_effector_position: float = 1e-4
    end_effector_orientation: float = 1e-3
    boundary_velocity: float = 1e-6

    def __post_init__(self):
        values = np.asarray(tuple(asdict(self).values()), dtype=float)
        if np.any(~np.isfinite(values)) or np.any(values <= 0.0):
            raise ValueError("acceptance thresholds must be finite and positive")

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class Problem1Options:
    """Numerical, objective, acceptance, and base-bound options."""

    solver: str = "ipopt"
    max_iterations: int = 1000
    tolerance: float = 1e-8
    acceptable_tolerance: float = 1e-6
    print_level: int = 0
    expand: bool = True
    base_velocity_limit: tuple[float, ...] = (
        2.0,
        2.0,
        2.0,
        4.0,
        4.0,
        4.0,
    )
    regularization: Problem1Regularization = field(
        default_factory=Problem1Regularization
    )
    acceptance: Problem1AcceptanceThresholds = field(
        default_factory=Problem1AcceptanceThresholds
    )
    solver_log_path: str | None = None

    def __post_init__(self):
        if self.solver != "ipopt":
            raise ValueError("Phase 2 supports only the Ipopt reference solver")
        if self.max_iterations <= 0:
            raise ValueError("max_iterations must be positive")
        if self.tolerance <= 0.0 or self.acceptable_tolerance <= 0.0:
            raise ValueError("solver tolerances must be positive")
        if not isinstance(self.regularization, Problem1Regularization):
            raise ValueError("regularization must be Problem1Regularization")
        if not isinstance(self.acceptance, Problem1AcceptanceThresholds):
            raise ValueError("acceptance must be Problem1AcceptanceThresholds")
        limit = np.asarray(self.base_velocity_limit, dtype=float)
        if limit.shape != (6,) or np.any(~np.isfinite(limit)) or np.any(limit <= 0):
            raise ValueError("base_velocity_limit must contain six positive values")


@dataclass(frozen=True)
class ResidualReport:
    """Residuals recomputed from trajectory arrays, independent of Opti."""

    primal_feasibility: float
    maximum_equality_residual: float
    maximum_inequality_violation: float
    maximum_joint_limit_violation: float
    maximum_velocity_limit_violation: float
    maximum_torque_limit_violation: float
    maximum_friction_constraint_violation: float
    maximum_configuration_defect: float
    maximum_velocity_defect: float
    maximum_inverse_dynamics_residual: float
    maximum_quaternion_norm_error: float
    fixed_base_configuration_error: float
    stance_foot_position_error: float
    end_effector_position_error: float
    end_effector_orientation_error: float
    boundary_velocity_norm: float

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class SolverMetadata:
    name: str
    version: str
    status: str
    success: bool
    objective_value: float | None
    iteration_count: int | None
    wall_clock_time_seconds: float
    error: str | None
    decision_variables: int
    constraints: int
    jacobian_nonzeros: int

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class TrajectoryResult:
    time: np.ndarray
    q: np.ndarray
    v: np.ndarray
    a: np.ndarray
    tau: np.ndarray
    contact_forces: np.ndarray
    contact_active: np.ndarray
    foot_targets: np.ndarray
    solver: SolverMetadata
    residuals: ResidualReport

    @property
    def lambda_(self) -> np.ndarray:
        """Paper notation alias; ``lambda`` itself is a Python keyword."""
        return self.contact_forces


def regularization_expressions(
    model: RoLoMaModel,
    task: TaskSpec,
    tau: Any,
    contact_forces: Any,
) -> tuple[Any, Any]:
    """Return the shared unweighted D-012 torque/contact objective terms.

    Both matrices use transcription layout: dimensions by control knot.
    """
    torque_scale = ca.DM(model.joint_torque_limit)
    force_scale = model.mass * 9.81 / 4.0
    torque_term = 0
    contact_term = 0
    for knot in range(task.segments):
        torque_term += task.step * ca.sumsqr(
            tau[:, knot] / torque_scale
        )
        contact_term += task.step * ca.sumsqr(
            contact_forces[:, knot] / force_scale
        )
    return torque_term, contact_term


def _maximum_absolute(value: np.ndarray) -> float:
    return float(np.max(np.abs(np.asarray(value)), initial=0.0))


def _orientation_error(current: np.ndarray, target: np.ndarray) -> float:
    return float(np.linalg.norm(pin.log3(target.T @ current)))


def validate_result(
    model: RoLoMaModel,
    task: TaskSpec,
    result: TrajectoryResult,
    options: Problem1Options,
) -> ResidualReport:
    """Independently recompute every Phase 2 acceptance residual."""
    q = np.asarray(result.q)
    v = np.asarray(result.v)
    a = np.asarray(result.a)
    tau = np.asarray(result.tau)
    forces = np.asarray(result.contact_forces)
    expected_shapes = {
        "q": (task.knots, model.nq),
        "v": (task.knots, model.nv),
        "a": (task.segments, model.nv),
        "tau": (task.segments, model.nj),
        "contact_forces": (task.segments, 4, 3),
    }
    actual_shapes = {
        "q": q.shape,
        "v": v.shape,
        "a": a.shape,
        "tau": tau.shape,
        "contact_forces": forces.shape,
    }
    if actual_shapes != expected_shapes:
        raise ValueError(f"Trajectory shapes {actual_shapes}, expected {expected_shapes}")

    h = task.step
    configuration_defect = 0.0
    velocity_defect = 0.0
    inverse_dynamics_residual = 0.0
    friction_constraint_violation = 0.0
    swing_force_residual = 0.0
    for k in range(task.segments):
        predicted_velocity = v[k] + h * a[k]
        velocity_defect = max(
            velocity_defect, _maximum_absolute(v[k + 1] - predicted_velocity)
        )
        predicted_configuration = model.integrate_numeric(q[k], h * v[k + 1])
        configuration_defect = max(
            configuration_defect,
            _maximum_absolute(model.difference_numeric(predicted_configuration, q[k + 1])),
        )
        effort = np.asarray(
            model.inverse_dynamics(q[k], v[k], a[k], forces[k].reshape(-1))
        ).reshape(-1)
        inverse_dynamics_residual = max(
            inverse_dynamics_residual,
            _maximum_absolute(effort[:6]),
            _maximum_absolute(effort[6:] - tau[k]),
        )
        for foot in range(4):
            if task.contacts.active[k, foot]:
                matrix, bound = friction_pyramid(task.friction_coefficients[foot])
                friction_constraint_violation = max(
                    friction_constraint_violation,
                    friction_violation(forces[k, foot], matrix, bound),
                )
            else:
                swing_force_residual = max(
                    swing_force_residual, _maximum_absolute(forces[k, foot])
                )

    initial_configuration_error = _maximum_absolute(q[0] - task.q_initial)
    quaternion_norm_error = float(
        np.max(np.abs(np.linalg.norm(q[:, 3:7], axis=1) - 1.0), initial=0.0)
    )
    boundary_velocity = max(
        _maximum_absolute(v[0]), _maximum_absolute(v[-1])
    )
    fixed_base_error = (
        _maximum_absolute(q[:, :7] - task.q_initial[:7])
        if task.fixed_base
        else 0.0
    )

    joint_limit_violation = bounds_violation(
        q[:, 7:], model.joint_position_lower, model.joint_position_upper
    )
    base_limit = np.asarray(options.base_velocity_limit)
    base_velocity_violation = bounds_violation(v[:, :6], -base_limit, base_limit)
    joint_velocity_violation = bounds_violation(
        v[:, 6:], -model.joint_velocity_limit, model.joint_velocity_limit
    )
    velocity_limit_violation = max(
        base_velocity_violation, joint_velocity_violation
    )
    torque_limit_violation = bounds_violation(
        tau, -model.joint_torque_limit, model.joint_torque_limit
    )

    stance_error = 0.0
    for knot in range(task.knots):
        segment = min(knot, task.segments - 1)
        positions = model.foot_positions_numeric(q[knot])
        for foot in range(4):
            if task.contacts.active[segment, foot]:
                stance_error = max(
                    stance_error,
                    _maximum_absolute(
                        positions[foot] - task.contacts.foot_targets[segment, foot]
                    ),
                )

    hand_position_error = 0.0
    hand_orientation_error = 0.0
    for target in task.end_effector_targets:
        current_position = np.asarray(
            model.end_effector_position(q[target.knot])
        ).reshape(-1)
        hand_position_error = max(
            hand_position_error,
            _maximum_absolute(current_position - target.position),
        )
        if target.rotation is not None:
            current_rotation = np.asarray(
                model.end_effector_rotation(q[target.knot])
            )
            hand_orientation_error = max(
                hand_orientation_error,
                _orientation_error(current_rotation, target.rotation),
            )

    maximum_equality_residual = max(
        initial_configuration_error,
        quaternion_norm_error,
        fixed_base_error,
        boundary_velocity,
        configuration_defect,
        velocity_defect,
        inverse_dynamics_residual,
        swing_force_residual,
        stance_error,
        hand_position_error,
        hand_orientation_error,
    )
    maximum_inequality_violation = max(
        joint_limit_violation,
        velocity_limit_violation,
        torque_limit_violation,
        friction_constraint_violation,
    )
    return ResidualReport(
        primal_feasibility=max(
            maximum_equality_residual, maximum_inequality_violation
        ),
        maximum_equality_residual=maximum_equality_residual,
        maximum_inequality_violation=maximum_inequality_violation,
        maximum_joint_limit_violation=joint_limit_violation,
        maximum_velocity_limit_violation=velocity_limit_violation,
        maximum_torque_limit_violation=torque_limit_violation,
        maximum_friction_constraint_violation=friction_constraint_violation,
        maximum_configuration_defect=configuration_defect,
        maximum_velocity_defect=velocity_defect,
        maximum_inverse_dynamics_residual=inverse_dynamics_residual,
        maximum_quaternion_norm_error=quaternion_norm_error,
        fixed_base_configuration_error=fixed_base_error,
        stance_foot_position_error=stance_error,
        end_effector_position_error=hand_position_error,
        end_effector_orientation_error=hand_orientation_error,
        boundary_velocity_norm=boundary_velocity,
    )


class Problem1Transcription:
    """CasADi/Ipopt transcription of paper Eqs. (3)–(13)."""

    def __init__(
        self,
        model: RoLoMaModel,
        task: TaskSpec,
        options: Problem1Options | None = None,
    ):
        self.model = model
        self.task = task
        self.options = options or Problem1Options()
        if task.q_initial.shape != (model.nq,):
            raise ValueError(
                f"q_initial must have shape {(model.nq,)}, got {task.q_initial.shape}"
            )
        self._validate_single_segment_task()
        self.opti = ca.Opti()
        self.q = self.opti.variable(model.nq, task.knots)
        self.v = self.opti.variable(model.nv, task.knots)
        self.a = self.opti.variable(model.nv, task.segments)
        self.tau = self.opti.variable(model.nj, task.segments)
        self.contact_forces = self.opti.variable(
            model.foot_force_dim, task.segments
        )
        self._build_constraints()
        self._build_objective()
        self._set_initial_guess()
        self._configure_solver()

    def _validate_single_segment_task(self) -> None:
        if self.task.segments != 1:
            return
        foot_positions = self.model.foot_positions_numeric(self.task.q_initial)
        for foot in range(4):
            if self.task.contacts.active[0, foot] and _maximum_absolute(
                foot_positions[foot] - self.task.contacts.foot_targets[0, foot]
            ) > 1e-10:
                raise ValueError(
                    "A one-segment zero-boundary task requires initial stance targets"
                )
        hand_position = np.asarray(
            self.model.end_effector_position(self.task.q_initial)
        ).reshape(-1)
        hand_rotation = np.asarray(
            self.model.end_effector_rotation(self.task.q_initial)
        )
        for target in self.task.end_effector_targets:
            if _maximum_absolute(hand_position - target.position) > 1e-10:
                raise ValueError(
                    "A one-segment zero-boundary task requires the initial hand pose"
                )
            if target.rotation is not None and _orientation_error(
                hand_rotation, target.rotation
            ) > 1e-10:
                raise ValueError(
                    "A one-segment zero-boundary task requires the initial hand pose"
                )

    @property
    def dimensions(self) -> dict[str, int]:
        jacobian = ca.jacobian(self.opti.g, self.opti.x)
        return {
            "decision_variables": int(self.opti.nx),
            "constraints": int(self.opti.ng),
            "jacobian_nonzeros": int(jacobian.sparsity().nnz()),
        }

    def _build_constraints(self) -> None:
        model = self.model
        task = self.task
        opti = self.opti
        h = task.step

        opti.subject_to(self.q[:, 0] == task.q_initial)
        opti.subject_to(self.v[:, 0] == 0)
        opti.subject_to(self.v[:, -1] == 0)

        position_lower = ca.repmat(ca.DM(model.joint_position_lower), 1, task.knots)
        position_upper = ca.repmat(ca.DM(model.joint_position_upper), 1, task.knots)
        opti.subject_to(opti.bounded(position_lower, self.q[7:, :], position_upper))

        base_limit = ca.DM(self.options.base_velocity_limit)
        joint_limit = ca.DM(model.joint_velocity_limit)
        opti.subject_to(
            opti.bounded(
                -ca.repmat(base_limit, 1, task.knots),
                self.v[:6, :],
                ca.repmat(base_limit, 1, task.knots),
            )
        )
        opti.subject_to(
            opti.bounded(
                -ca.repmat(joint_limit, 1, task.knots),
                self.v[6:, :],
                ca.repmat(joint_limit, 1, task.knots),
            )
        )
        torque_limit = ca.DM(model.joint_torque_limit)
        opti.subject_to(
            opti.bounded(
                -ca.repmat(torque_limit, 1, task.segments),
                self.tau,
                ca.repmat(torque_limit, 1, task.segments),
            )
        )

        # q has one more scalar than its tangent space because of the base
        # quaternion; Eq. (13) alone does not fix quaternion scale.
        for knot in range(1, task.knots):
            if task.fixed_base:
                opti.subject_to(self.q[:7, knot] == task.q_initial[:7])
            else:
                opti.subject_to(ca.sumsqr(self.q[3:7, knot]) == 1.0)

        for k in range(task.segments):
            next_velocity = self.v[:, k] + h * self.a[:, k]
            opti.subject_to(self.v[:, k + 1] == next_velocity)
            integrated = model.integrate(self.q[:, k], h * self.v[:, k + 1])
            opti.subject_to(
                model.difference(integrated, self.q[:, k + 1]) == 0
            )

            effort = model.inverse_dynamics(
                self.q[:, k],
                self.v[:, k],
                self.a[:, k],
                self.contact_forces[:, k],
            )
            opti.subject_to(effort[:6] == 0)
            opti.subject_to(effort[6:] == self.tau[:, k])

            for foot in range(4):
                foot_force = self.contact_forces[3 * foot : 3 * (foot + 1), k]
                if task.contacts.active[k, foot]:
                    matrix, bound = friction_pyramid(
                        task.friction_coefficients[foot]
                    )
                    opti.subject_to(ca.DM(matrix) @ foot_force <= ca.DM(bound))
                else:
                    opti.subject_to(foot_force == 0)

        # The initial configuration is fixed, so its foot/hand consistency is
        # validated before/after the solve rather than adding duplicate rows.
        for knot in range(1, task.knots):
            segment = min(knot, task.segments - 1)
            foot_positions = model.foot_positions(self.q[:, knot])
            for foot in range(4):
                if task.contacts.active[segment, foot]:
                    # For the one-segment static fixture, q[1] == q[0] is
                    # already implied by v[1] == 0 and Eq. (13). Repeating
                    # fixed-q kinematics would make the NLP overconstrained.
                    if task.segments == 1:
                        continue
                    opti.subject_to(
                        foot_positions[foot, :].T
                        == task.contacts.foot_targets[segment, foot]
                    )

        for target in task.end_effector_targets:
            if target.knot == 0:
                continue
            if task.segments == 1:
                continue
            q_knot = self.q[:, target.knot]
            opti.subject_to(
                model.end_effector_position(q_knot) == target.position
            )
            if target.rotation is not None:
                rotation_error = model.end_effector_orientation_error(
                    q_knot, target.rotation
                )
                opti.subject_to(rotation_error == 0)

    def _build_objective(self) -> None:
        regularization = self.options.regularization
        (
            self.torque_regularization_expression,
            self.contact_force_regularization_expression,
        ) = regularization_expressions(
            self.model,
            self.task,
            self.tau,
            self.contact_forces,
        )
        objective = (
            regularization.torque_weight
            * self.torque_regularization_expression
            + regularization.contact_force_weight
            * self.contact_force_regularization_expression
        )
        self.opti.minimize(objective)

    def _goal_configuration_guess(self) -> np.ndarray:
        """Find a small arm-only IK seed for the final hand-pose constraint."""
        q_initial = np.asarray(self.task.q_initial).copy()
        candidates = [
            target
            for target in self.task.end_effector_targets
            if target.knot == self.task.segments
        ]
        if not candidates or self.task.segments < 2:
            return q_initial

        from scipy.optimize import least_squares

        target = candidates[-1]
        arm_slice = slice(19, 25)

        def error(arm_configuration: np.ndarray) -> np.ndarray:
            q_value = q_initial.copy()
            q_value[arm_slice] = arm_configuration
            position = np.asarray(
                self.model.end_effector_position(q_value)
            ).reshape(-1)
            values = [position - target.position]
            if target.rotation is not None:
                rotation = np.asarray(
                    self.model.end_effector_rotation(q_value)
                )
                values.append(pin.log3(target.rotation.T @ rotation))
            return np.concatenate(values)

        solution = least_squares(
            error,
            q_initial[arm_slice],
            bounds=(
                self.model.joint_position_lower[-6:],
                self.model.joint_position_upper[-6:],
            ),
            xtol=1e-12,
            ftol=1e-12,
            gtol=1e-12,
            max_nfev=200,
        )
        if not solution.success or _maximum_absolute(error(solution.x)) > 1e-6:
            return q_initial
        q_goal = q_initial.copy()
        q_goal[arm_slice] = solution.x
        return q_goal

    def _set_initial_guess(self) -> None:
        model = self.model
        task = self.task
        h = task.step
        q_goal = self._goal_configuration_guess()
        tangent_goal = model.difference_numeric(task.q_initial, q_goal)
        q_guess = np.zeros((task.knots, model.nq))
        if task.segments == 1:
            progress = np.zeros(task.knots)
        else:
            phase = np.minimum(
                np.arange(task.knots, dtype=float) / (task.segments - 1), 1.0
            )
            progress = phase * phase * (3.0 - 2.0 * phase)
        for knot, fraction in enumerate(progress):
            q_guess[knot] = model.integrate_numeric(
                task.q_initial, fraction * tangent_goal
            )

        v_guess = np.zeros((task.knots, model.nv))
        for k in range(task.segments):
            v_guess[k + 1] = (
                model.difference_numeric(q_guess[k], q_guess[k + 1]) / h
            )
        a_guess = np.diff(v_guess, axis=0) / h

        force_guess = np.zeros((task.segments, model.foot_force_dim))
        tau_guess = np.zeros((task.segments, model.nj))
        for k in range(task.segments):
            zero_forces = np.zeros(model.foot_force_dim)
            no_contact_effort = np.asarray(
                model.inverse_dynamics(
                    q_guess[k], v_guess[k], a_guess[k], zero_forces
                )
            ).reshape(-1)
            support = model.support_jacobian_numeric(q_guess[k])
            active_columns: list[int] = []
            for foot in range(4):
                if task.contacts.active[k, foot]:
                    active_columns.extend(range(3 * foot, 3 * (foot + 1)))
            if active_columns:
                base_map = support[:, :6].T[:, active_columns]
                active_force = np.linalg.lstsq(
                    base_map, no_contact_effort[:6], rcond=None
                )[0]
                force_guess[k, active_columns] = active_force
            effort = np.asarray(
                model.inverse_dynamics(
                    q_guess[k], v_guess[k], a_guess[k], force_guess[k]
                )
            ).reshape(-1)
            tau_guess[k] = effort[6:]

        self.opti.set_initial(self.q, q_guess.T)
        self.opti.set_initial(self.v, v_guess.T)
        self.opti.set_initial(self.a, a_guess.T)
        self.opti.set_initial(self.tau, tau_guess.T)
        self.opti.set_initial(self.contact_forces, force_guess.T)

    def solver_options(self) -> dict[str, Any]:
        """Return the tested Problem 1 Ipopt options for shared transcriptions."""
        options: dict[str, Any] = {
            "expand": self.options.expand,
            "print_time": False,
            "ipopt.print_level": self.options.print_level,
            "ipopt.max_iter": self.options.max_iterations,
            "ipopt.tol": self.options.tolerance,
            "ipopt.acceptable_tol": self.options.acceptable_tolerance,
            "ipopt.mu_strategy": "adaptive",
            # Pinocchio's SO(3) logarithm has singular exact second
            # derivatives at zero rotation error. The paper also used a
            # limited-memory BFGS Hessian approximation (Sec. 3.6).
            "ipopt.hessian_approximation": "limited-memory",
        }
        if self.options.solver_log_path is not None:
            options["ipopt.output_file"] = self.options.solver_log_path
            options["ipopt.file_print_level"] = max(self.options.print_level, 3)
        return options

    def _configure_solver(self) -> None:
        options = self.solver_options()
        self.opti.solver(self.options.solver, options)

    def solve_values(
        self, *, solver_version: str
    ) -> tuple[Any, SolverMetadata]:
        """Solve the current Opti graph and return its value accessor/metadata."""
        started = time.perf_counter()
        error = None
        try:
            solution = self.opti.solve()
            stats = solution.stats()
            value = solution.value
        except RuntimeError as exception:
            stats = self.opti.stats()
            value = self.opti.debug.value
            error = f"{type(exception).__name__}: {exception}"
        elapsed = time.perf_counter() - started
        success = bool(stats.get("success", False)) and error is None
        objective_value = None
        try:
            objective_value = float(value(self.opti.f))
        except Exception:
            pass
        dimensions = self.dimensions
        metadata = SolverMetadata(
            name=self.options.solver,
            version=solver_version,
            status=str(
                stats.get("return_status", "EXCEPTION" if error else "UNKNOWN")
            ),
            success=success,
            objective_value=objective_value,
            iteration_count=stats.get("iter_count"),
            wall_clock_time_seconds=elapsed,
            error=error,
            **dimensions,
        )
        return value, metadata

    def trajectory_from_values(
        self, value: Any, solver: SolverMetadata
    ) -> TrajectoryResult:
        """Extract and independently validate the shared Problem 1 variables."""
        q = np.asarray(value(self.q)).T
        v = np.asarray(value(self.v)).T
        a = np.asarray(value(self.a)).reshape(
            self.model.nv, self.task.segments
        ).T
        tau = np.asarray(value(self.tau)).reshape(
            self.model.nj, self.task.segments
        ).T
        forces = np.asarray(value(self.contact_forces)).reshape(
            self.model.foot_force_dim, self.task.segments
        ).T.reshape(self.task.segments, 4, 3)
        placeholder = ResidualReport(*([float("inf")] * 16))
        provisional_result = TrajectoryResult(
            time=self.task.time,
            q=q,
            v=v,
            a=a,
            tau=tau,
            contact_forces=forces,
            contact_active=np.asarray(self.task.contacts.active).copy(),
            foot_targets=np.asarray(self.task.contacts.foot_targets).copy(),
            solver=solver,
            residuals=placeholder,
        )
        residuals = validate_result(
            self.model, self.task, provisional_result, self.options
        )
        return TrajectoryResult(
            **{
                **provisional_result.__dict__,
                "residuals": residuals,
            }
        )

    def solve(self, *, solver_version: str) -> TrajectoryResult:
        value, metadata = self.solve_values(solver_version=solver_version)
        return self.trajectory_from_values(value, metadata)
