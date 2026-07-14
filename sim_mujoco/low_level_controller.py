# sim_mujoco/low_level_controller.py

from __future__ import annotations

import numpy as np

from sim_mujoco.mpc_runtime import MPCPlan


class LowLevelController:
    def __init__(
        self,
        torque_min: np.ndarray,
        torque_max: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
    ) -> None:
        self.torque_min = np.asarray(torque_min)
        self.torque_max = np.asarray(torque_max)
        self.kp = np.asarray(kp)
        self.kd = np.asarray(kd)

    def command(
        self,
        plan: MPCPlan,
        current_time: float,
        q_measured: np.ndarray,
        v_measured: np.ndarray,
    ) -> np.ndarray:
        # 必须相对于状态测量时刻，而不是 plan 到达时刻。
        age = max(
            0.0,
            current_time - plan.measurement_time,
        )

        dt0 = float(plan.dts[0])
        dt1 = float(plan.dts[1])

        if age <= dt0:
            segment = 0
            local_time = age
            segment_dt = dt0
        else:
            segment = 1
            local_time = min(age - dt0, dt1)
            segment_dt = dt1

        alpha = np.clip(
            local_time / segment_dt,
            0.0,
            1.0,
        )

        tau_ff = (
            plan.tau[segment]
            + alpha
            * (
                plan.tau[segment + 1]
                - plan.tau[segment]
            )
        )

        # Pinocchio q: base occupies 7 entries
        q_des = (
            plan.q[segment, 7:]
            + plan.v[segment, 6:] * local_time
        )

        v_des = (
            plan.v[segment, 6:]
            + plan.a[segment, 6:] * local_time
        )

        tau = (
            tau_ff
            + self.kp * (q_des - q_measured)
            + self.kd * (v_des - v_measured)
        )

        return np.clip(
            tau,
            self.torque_min,
            self.torque_max,
        )