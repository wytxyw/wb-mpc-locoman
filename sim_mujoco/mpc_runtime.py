# sim_mujoco/mpc_runtime.py

from __future__ import annotations

from dataclasses import dataclass
import time

import numpy as np
import pinocchio as pin

from args import DYN_ARGS, SOLVER_ARGS
from optimization import make_ocp
from utils.robot import B2_Z1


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

    solve_time: float = 0.0


class WBMPCController:
    def __init__(self) -> None:
        self.robot = B2_Z1(
            reference_pose="standing_with_arm_up",
            arm_joints=4,
        )
        self.robot.set_gait_sequence("trot", 0.8)
        pin.computeAllTerms(
            self.robot.model,
            self.robot.data,
            self.robot.q0,
            np.zeros(self.robot.model.nv),
        )
        if not np.isfinite(self.robot.data.mass[0]) or self.robot.data.mass[0] <= 0.0:
            raise RuntimeError("Pinocchio failed to initialize the robot mass")

        self.ocp = make_ocp(
            dynamics="whole_body_rnea",
            dyn_args=DYN_ARGS["whole_body_rnea"],
            robot=self.robot,
            nodes=14,
            tau_nodes=3,
            warm_start=True,
        )

        self.ocp.set_time_params(
            dt_min=0.015,
            dt_max=0.08,
        )
        self.ocp.set_swing_params(
            swing_height=0.07,
            swing_vel_limits=[0.1, -0.2],
        )

        self.base_vel_des = np.zeros(6)
        self.arm_vel_des = np.zeros(3)
        self.arm_force_des = np.zeros(3)

        self.ocp.set_tracking_targets(
            self.base_vel_des,
            self.arm_vel_des,
            self.arm_force_des,
        )

        solver_args = {
            "opts": {
                **SOLVER_ARGS["fatrop"]["opts"],
                "print_time": False,
            }
        }
        self.ocp.init_solver("fatrop", solver_args)

        self.solver_function = self.ocp.solver_function

    def set_targets(
        self,
        base_velocity: np.ndarray,
        arm_velocity: np.ndarray,
        arm_force: np.ndarray,
    ) -> None:
        targets = (
            ("base_velocity", base_velocity, (6,)),
            ("arm_velocity", arm_velocity, (3,)),
            ("arm_force", arm_force, (3,)),
        )
        values = []
        for name, target, shape in targets:
            value = np.asarray(target, dtype=float)
            if value.shape != shape or not np.all(np.isfinite(value)):
                raise ValueError(f"{name} must have shape {shape} and finite values")
            values.append(value.copy())
        self.base_vel_des, self.arm_vel_des, self.arm_force_des = values

    def solve(
        self,
        q: np.ndarray,
        v: np.ndarray,
        measurement_time: float,
    ) -> MPCPlan:
        q = np.asarray(q, dtype=float)
        v = np.asarray(v, dtype=float)
        if q.shape != (self.robot.nq,) or v.shape != (self.robot.nv,):
            raise ValueError(
                f"Expected q/v shapes {(self.robot.nq,)}/{(self.robot.nv,)}, "
                f"got {q.shape}/{v.shape}"
            )
        if not np.all(np.isfinite(q)) or not np.all(np.isfinite(v)):
            raise ValueError("MPC state contains NaN or Inf")
        if not np.isfinite(measurement_time):
            raise ValueError("measurement_time must be finite")

        solve_start = time.perf_counter()
        x_init = np.concatenate((q, v))

        self.ocp.set_tracking_targets(
            self.base_vel_des,
            self.arm_vel_des,
            self.arm_force_des,
        )

        # 更新初始状态、gait schedule 和 warm start
        self.ocp.update_params(
            x_init,
            measurement_time,
        )

        solver_params = self.ocp.get_solver_params()
        raw_solution = self.solver_function(*solver_params)

        if isinstance(raw_solution, (tuple, list)):
            if len(raw_solution) != 1:
                raise RuntimeError(f"Unexpected solver output count: {len(raw_solution)}")
            raw_solution = raw_solution[0]

        sol_x = np.asarray(raw_solution).reshape(-1)
        expected_size = int(self.ocp.opti.x.numel())
        if sol_x.size != expected_size:
            raise RuntimeError(
                f"Solver returned {sol_x.size} variables, expected {expected_size}"
            )
        if not np.all(np.isfinite(sol_x)):
            raise FloatingPointError("MPC solver returned NaN or Inf")

        # 清除仅用于可视化/日志的累计列表。
        # DX_prev、U_prev 不清除，因为它们用于 warm start。
        self.ocp.q_sol.clear()
        self.ocp.v_sol.clear()
        self.ocp.a_sol.clear()
        self.ocp.forces_sol.clear()
        self.ocp.tau_sol.clear()

        self.ocp.retract_stacked_sol(
            sol_x,
            retract_all=True,
        )

        dts = np.array([
            float(self.ocp.opti.value(dt))
            for dt in self.ocp.dts
        ])

        num_control_nodes = self.ocp.tau_nodes
        fields = {
            "q": self.ocp.q_sol,
            "v": self.ocp.v_sol,
            "a": self.ocp.a_sol,
            "forces": self.ocp.forces_sol,
            "tau": self.ocp.tau_sol,
        }
        for name, values in fields.items():
            if len(values) < num_control_nodes:
                raise RuntimeError(
                    f"Retracted {name} has {len(values)} nodes, "
                    f"expected at least {num_control_nodes}"
                )

        arrays = {
            name: np.stack([
                np.asarray(value, dtype=float).reshape(-1)
                for value in values[:num_control_nodes]
            ])
            for name, values in fields.items()
        }
        expected_shapes = {
            "q": (num_control_nodes, self.robot.nq),
            "v": (num_control_nodes, self.robot.nv),
            "a": (num_control_nodes, self.robot.nv),
            "forces": (num_control_nodes, self.robot.nf),
            "tau": (num_control_nodes, self.robot.nj),
        }
        invalid_shapes = {
            name: value.shape
            for name, value in arrays.items()
            if value.shape != expected_shapes[name]
        }
        if invalid_shapes:
            raise RuntimeError(f"Retracted MPC plan has invalid shapes: {invalid_shapes}")
        if not np.all(np.isfinite(dts[:num_control_nodes])) or np.any(
            dts[:num_control_nodes] <= 0.0
        ) or not all(
            np.all(np.isfinite(value)) for value in arrays.values()
        ):
            raise FloatingPointError("Retracted MPC plan contains invalid values")

        return MPCPlan(
            measurement_time=measurement_time,
            available_time=measurement_time,
            dts=dts[:num_control_nodes],
            q=arrays["q"],
            v=arrays["v"],
            a=arrays["a"],
            forces=arrays["forces"],
            tau=arrays["tau"],
            solve_time=time.perf_counter() - solve_start,
        )
