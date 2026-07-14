# sim_mujoco/mpc_runtime.py

from __future__ import annotations

from dataclasses import dataclass

import casadi as ca
import numpy as np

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

        self.ocp.init_solver(
            "fatrop",
            SOLVER_ARGS["fatrop"],
        )

        self.solver_function = self.ocp.solver_function

    def set_targets(
        self,
        base_velocity: np.ndarray,
        arm_velocity: np.ndarray,
        arm_force: np.ndarray,
    ) -> None:
        self.base_vel_des = np.asarray(base_velocity, dtype=float)
        self.arm_vel_des = np.asarray(arm_velocity, dtype=float)
        self.arm_force_des = np.asarray(arm_force, dtype=float)

    def solve(
        self,
        q: np.ndarray,
        v: np.ndarray,
        measurement_time: float,
    ) -> MPCPlan:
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
            raw_solution = raw_solution[0]

        sol_x = np.asarray(raw_solution).reshape(-1)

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

        # 低层控制只需要前三个带 torque 的节点
        num_control_nodes = 3

        return MPCPlan(
            measurement_time=measurement_time,
            available_time=measurement_time,
            dts=dts[:num_control_nodes],
            q=np.stack([
                np.asarray(x).reshape(-1)
                for x in self.ocp.q_sol[:num_control_nodes]
            ]),
            v=np.stack([
                np.asarray(x).reshape(-1)
                for x in self.ocp.v_sol[:num_control_nodes]
            ]),
            a=np.stack([
                np.asarray(x).reshape(-1)
                for x in self.ocp.a_sol[:num_control_nodes]
            ]),
            forces=np.stack([
                np.asarray(x).reshape(-1)
                for x in self.ocp.forces_sol[:num_control_nodes]
            ]),
            tau=np.stack([
                np.asarray(x).reshape(-1)
                for x in self.ocp.tau_sol[:num_control_nodes]
            ]),
        )