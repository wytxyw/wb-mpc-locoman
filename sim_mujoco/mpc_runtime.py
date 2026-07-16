from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
import time

import casadi as ca
import numpy as np

from args import DYN_ARGS, SOLVER_ARGS
from optimization import make_ocp


@dataclass
class MPCTiming:
    """Wall-clock timing of one MPC update.

    The timestamps use time.perf_counter(), so durations are suitable for
    deadline and latency measurements but are not calendar timestamps.
    """

    measurement_wall_time: float
    request_wall_time: float
    solve_start_wall_time: float
    ready_wall_time: float

    queue_delay: float
    parameter_update_time: float
    parameter_pack_time: float
    solver_time: float
    solution_unpack_time: float
    constraint_check_time: float
    retract_time: float
    plan_extraction_time: float
    total_runtime: float
    measurement_to_ready: float


@dataclass
class MPCPlan:
    sequence: int
    measurement_time: float
    dts: np.ndarray
    q: np.ndarray
    v: np.ndarray
    a: np.ndarray
    forces: np.ndarray
    tau: np.ndarray
    timing: MPCTiming
    constraint_violation: float = np.nan

    @property
    def solve_time(self) -> float:
        """Compatibility alias: pure numerical solver call time."""

        return self.timing.solver_time


class WBMPCController:
    """Runtime wrapper around the original repository OCP classes."""

    def __init__(
        self,
        robot,
        dynamics: str,
        base_vel_des: np.ndarray,
        arm_vel_des: np.ndarray,
        arm_force_des: np.ndarray,
        nodes: int,
        tau_nodes: int,
        dt_min: float,
        dt_max: float,
        swing_height: float,
        swing_vel_limits: list[float],
        solver: str,
        warm_start: bool,
        compile_solver: bool = False,
        load_compiled_solver: str | None = None,
        plan_nodes: int = 3,
        constraint_check_period: int = 0,
    ) -> None:
        self.robot = robot
        self.solver = solver
        self.plan_nodes = min(plan_nodes, nodes - 1)
        self.constraint_check_period = constraint_check_period
        self.solve_count = 0
        self.plan_sequence = 0

        if load_compiled_solver is not None:
            assert solver == "fatrop", "Compiled loading is supported for Fatrop"

        self.ocp = make_ocp(
            dynamics=dynamics,
            dyn_args=DYN_ARGS[dynamics],
            robot=robot,
            nodes=nodes,
            tau_nodes=tau_nodes,
            warm_start=warm_start,
        )
        self.ocp.set_time_params(dt_min, dt_max)
        self.ocp.set_swing_params(swing_height, swing_vel_limits)
        self.ocp.set_tracking_targets(
            base_vel_des,
            arm_vel_des,
            arm_force_des,
        )

        solver_args = deepcopy(SOLVER_ARGS[solver])
        if solver in ("fatrop", "ipopt"):
            solver_args["opts"]["print_time"] = False

        self.ocp.init_solver(solver, solver_args)

        if compile_solver:
            self.ocp.compile_solver()

        self.solver_function = None
        if solver in ("fatrop", "ipopt"):
            if load_compiled_solver is None:
                self.solver_function = self.ocp.solver_function
            else:
                library = Path(load_compiled_solver)
                if not library.is_absolute():
                    repo_root = Path(__file__).resolve().parents[1]
                    library = repo_root / "codegen" / "lib" / library
                self.solver_function = ca.external(
                    "solver_function",
                    str(library),
                )

    def set_tracking_targets(
        self,
        base_vel_des: np.ndarray,
        arm_vel_des: np.ndarray,
        arm_force_des: np.ndarray,
    ) -> None:
        self.ocp.set_tracking_targets(
            base_vel_des,
            arm_vel_des,
            arm_force_des,
        )

    def _clear_retracted_solution(self) -> None:
        for name in ("q_sol", "v_sol", "a_sol", "forces_sol", "tau_sol"):
            values = getattr(self.ocp, name, None)
            if values is not None:
                values.clear()

    def _set_solution_as_initial(self) -> None:
        for variable, value in zip(self.ocp.DX_opt, self.ocp.DX_prev):
            self.ocp.opti.set_initial(variable, value)
        for variable, value in zip(self.ocp.U_opt, self.ocp.U_prev):
            self.ocp.opti.set_initial(variable, value)

    def _value(self, expression) -> np.ndarray:
        return np.asarray(
            self.ocp.opti.value(expression, self.ocp.opti.initial())
        ).reshape(-1)

    def _extract_plan(self) -> tuple[np.ndarray, ...]:
        """Recover the first physical nodes used by the low-level controller."""

        self._set_solution_as_initial()
        q_plan, v_plan, a_plan, force_plan, tau_plan = [], [], [], [], []

        for node in range(self.plan_nodes):
            q = self._value(self.ocp.get_q(node))
            v = self._value(self.ocp.get_v(node))
            forces = self._value(self.ocp.get_forces(node))

            if hasattr(self.ocp, "get_a"):
                a = self._value(self.ocp.get_a(node))
            else:
                dt = float(self.ocp.opti.value(self.ocp.dts[node]))
                v_next = self._value(self.ocp.get_v(node + 1))
                a = (v_next - v) / dt
                a_base = self.ocp.dyn.base_acc_dynamics()(
                    q, v, a[6:], forces
                )
                a = np.concatenate((np.asarray(a_base).reshape(-1), a[6:]))

            tau = np.array([])
            if hasattr(self.ocp, "get_tau"):
                tau = self._value(self.ocp.get_tau(node))
            if tau.size != self.robot.nj:
                tau = self.ocp.dyn.rnea_dynamics()(q, v, a, forces)
                tau = np.asarray(tau).reshape(-1)[6:]

            q_plan.append(q)
            v_plan.append(v)
            a_plan.append(a)
            force_plan.append(forces)
            tau_plan.append(tau)

        dts = np.array([
            float(self.ocp.opti.value(dt))
            for dt in self.ocp.dts[:self.plan_nodes]
        ])

        return (
            dts,
            np.stack(q_plan),
            np.stack(v_plan),
            np.stack(a_plan),
            np.stack(force_plan),
            np.stack(tau_plan),
        )

    def _check_constraints(self, solution: np.ndarray) -> float:
        stacked_params = self.ocp.opti.value(self.ocp.opti.p)
        g, lbg, ubg = self.ocp.g_data(solution, stacked_params)
        return float(self.ocp.constr_viol_norm_inf(g, lbg, ubg))

    def solve(
        self,
        q: np.ndarray,
        v: np.ndarray,
        measurement_time: float,
        measurement_wall_time: float,
        request_wall_time: float | None = None,
    ) -> MPCPlan:
        """Solve one MPC problem and time each real-time relevant stage."""

        if request_wall_time is None:
            request_wall_time = time.perf_counter()

        solve_start_wall_time = time.perf_counter()
        total_start = solve_start_wall_time

        stage_start = time.perf_counter()
        self.ocp.update_params(np.concatenate((q, v)), measurement_time)
        self._clear_retracted_solution()
        parameter_update_time = time.perf_counter() - stage_start

        parameter_pack_time = 0.0
        solution_unpack_time = 0.0
        constraint_check_time = 0.0
        retract_time = 0.0
        constraint_violation = np.nan

        if self.solver in ("fatrop", "ipopt"):
            stage_start = time.perf_counter()
            params = self.ocp.get_solver_params()
            parameter_pack_time = time.perf_counter() - stage_start

            stage_start = time.perf_counter()
            raw_solution = self.solver_function(*params)
            solver_time = time.perf_counter() - stage_start

            stage_start = time.perf_counter()
            if isinstance(raw_solution, (tuple, list)):
                raw_solution = raw_solution[0]
            solution = np.asarray(raw_solution).reshape(-1)
            solution_unpack_time = time.perf_counter() - stage_start

            check_constraints = (
                self.constraint_check_period > 0
                and self.solve_count % self.constraint_check_period == 0
            )
            if check_constraints:
                stage_start = time.perf_counter()
                constraint_violation = self._check_constraints(solution)
                constraint_check_time = time.perf_counter() - stage_start

            stage_start = time.perf_counter()
            self.ocp.retract_stacked_sol(solution, retract_all=False)
            retract_time = time.perf_counter() - stage_start

        else:
            stage_start = time.perf_counter()
            self.ocp.solve(retract_all=False)
            solver_time = time.perf_counter() - stage_start
            constraint_violation = float(self.ocp.constr_viol)

        stage_start = time.perf_counter()
        dts, q_plan, v_plan, a_plan, forces, tau = self._extract_plan()
        plan_extraction_time = time.perf_counter() - stage_start

        ready_wall_time = time.perf_counter()
        total_runtime = ready_wall_time - total_start

        timing = MPCTiming(
            measurement_wall_time=measurement_wall_time,
            request_wall_time=request_wall_time,
            solve_start_wall_time=solve_start_wall_time,
            ready_wall_time=ready_wall_time,
            queue_delay=solve_start_wall_time - request_wall_time,
            parameter_update_time=parameter_update_time,
            parameter_pack_time=parameter_pack_time,
            solver_time=solver_time,
            solution_unpack_time=solution_unpack_time,
            constraint_check_time=constraint_check_time,
            retract_time=retract_time,
            plan_extraction_time=plan_extraction_time,
            total_runtime=total_runtime,
            measurement_to_ready=ready_wall_time - measurement_wall_time,
        )

        plan = MPCPlan(
            sequence=self.plan_sequence,
            measurement_time=measurement_time,
            dts=dts,
            q=q_plan,
            v=v_plan,
            a=a_plan,
            forces=forces,
            tau=tau,
            timing=timing,
            constraint_violation=constraint_violation,
        )

        self.solve_count += 1
        self.plan_sequence += 1
        return plan
