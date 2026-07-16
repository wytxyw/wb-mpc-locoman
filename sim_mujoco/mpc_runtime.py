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
class MPCPlan:
    measurement_time: float
    available_time: float
    dts: np.ndarray
    q: np.ndarray
    v: np.ndarray
    a: np.ndarray
    forces: np.ndarray
    tau: np.ndarray
    solve_time: float
    constraint_violation: float


class WBMPCController:
    """Thin runtime wrapper around the original repository OCP classes."""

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
    ) -> None:
        self.robot = robot
        self.solver = solver
        self.plan_nodes = min(plan_nodes, nodes - 1)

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

    def _solve_function(self) -> float:
        params = self.ocp.get_solver_params()
        solution = self.solver_function(*params)
        if isinstance(solution, (tuple, list)):
            solution = solution[0]
        solution = np.asarray(solution).reshape(-1)

        stacked_params = self.ocp.opti.value(self.ocp.opti.p)
        g, lbg, ubg = self.ocp.g_data(solution, stacked_params)
        violation = self.ocp.constr_viol_norm_inf(g, lbg, ubg)

        # retract_all=False stores DX_prev and U_prev for warm starting without
        # accumulating a complete visualization trajectory on every MPC call.
        self.ocp.retract_stacked_sol(solution, retract_all=False)
        return float(violation)

    def _solve_osqp(self) -> float:
        self.ocp.solve(retract_all=False)
        return float(self.ocp.constr_viol)

    def _set_solution_as_initial(self) -> None:
        """Expose DX_prev/U_prev to CasADi for evaluating symbolic node data."""

        for variable, value in zip(self.ocp.DX_opt, self.ocp.DX_prev):
            self.ocp.opti.set_initial(variable, value)
        for variable, value in zip(self.ocp.U_opt, self.ocp.U_prev):
            self.ocp.opti.set_initial(variable, value)

    def _value(self, expression) -> np.ndarray:
        return np.asarray(
            self.ocp.opti.value(expression, self.ocp.opti.initial())
        ).reshape(-1)

    def _extract_plan(self) -> tuple[np.ndarray, ...]:
        """Recover the first few physical nodes for the low-level controller."""

        self._set_solution_as_initial()
        q_plan, v_plan, a_plan, force_plan, tau_plan = [], [], [], [], []

        for node in range(self.plan_nodes):
            q = self._value(self.ocp.get_q(node))
            v = self._value(self.ocp.get_v(node))
            forces = self._value(self.ocp.get_forces(node))

            if hasattr(self.ocp, "get_a"):
                a = self._value(self.ocp.get_a(node))
            else:
                # Centroidal-velocity formulation: recover joint acceleration
                # from neighboring velocity nodes, then use its base dynamics.
                dt = float(self.ocp.opti.value(self.ocp.dts[node]))
                v_next = self._value(self.ocp.get_v(node + 1))
                a = (v_next - v) / dt
                a_base = self.ocp.dyn.base_acc_dynamics()(
                    q, v, a[6:], forces
                )
                a = np.concatenate((np.asarray(a_base).reshape(-1), a[6:]))

            # Torque-input formulations expose tau directly. Acceleration and
            # centroidal formulations recover it from inverse dynamics.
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

    def solve(
        self,
        q: np.ndarray,
        v: np.ndarray,
        measurement_time: float,
    ) -> MPCPlan:
        """Solve one MPC problem from a measured MuJoCo state."""

        self.ocp.update_params(np.concatenate((q, v)), measurement_time)
        self._clear_retracted_solution()

        start = time.perf_counter()
        if self.solver in ("fatrop", "ipopt"):
            constraint_violation = self._solve_function()
        else:
            constraint_violation = self._solve_osqp()
        solve_time = time.perf_counter() - start

        dts, q_plan, v_plan, a_plan, forces, tau = self._extract_plan()

        return MPCPlan(
            measurement_time=measurement_time,
            available_time=measurement_time,
            dts=dts,
            q=q_plan,
            v=v_plan,
            a=a_plan,
            forces=forces,
            tau=tau,
            solve_time=solve_time,
            constraint_violation=constraint_violation,
        )
