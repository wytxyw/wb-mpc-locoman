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
        self.torque_min = np.asarray(torque_min, dtype=float)
        self.torque_max = np.asarray(torque_max, dtype=float)
        self.kp = np.asarray(kp, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        shapes = {x.shape for x in (self.torque_min, self.torque_max, self.kp, self.kd)}
        if len(shapes) != 1 or self.kp.ndim != 1:
            raise ValueError("Torque limits and gains must have the same vector shape")
        if not all(
            np.all(np.isfinite(x))
            for x in (self.torque_min, self.torque_max, self.kp, self.kd)
        ):
            raise ValueError("Torque limits and gains must be finite")
        if np.any(self.torque_min > self.torque_max):
            raise ValueError("Invalid torque limits")
        if np.any(self.kp < 0.0) or np.any(self.kd < 0.0):
            raise ValueError("PD gains must be non-negative")

    @property
    def joint_count(self) -> int:
        return self.kp.size

    def pd_command(
        self,
        q_desired: np.ndarray,
        v_desired: np.ndarray,
        q_measured: np.ndarray,
        v_measured: np.ndarray,
        tau_feedforward: np.ndarray | None = None,
    ) -> np.ndarray:
        values = [q_desired, v_desired, q_measured, v_measured]
        if tau_feedforward is None:
            tau_feedforward = np.zeros(self.joint_count)
        values.append(tau_feedforward)
        arrays = [np.asarray(value, dtype=float) for value in values]
        if any(value.shape != (self.joint_count,) for value in arrays):
            raise ValueError(f"Controller vectors must have shape {(self.joint_count,)}")
        if not all(np.all(np.isfinite(value)) for value in arrays):
            raise ValueError("Controller input contains NaN or Inf")

        q_desired, v_desired, q_measured, v_measured, tau_feedforward = arrays
        tau = (
            tau_feedforward
            + self.kp * (q_desired - q_measured)
            + self.kd * (v_desired - v_measured)
        )
        if not np.all(np.isfinite(tau)):
            raise FloatingPointError("Controller produced NaN or Inf")
        return np.clip(tau, self.torque_min, self.torque_max)

    def command(
        self,
        plan: MPCPlan,
        current_time: float,
        q_measured: np.ndarray,
        v_measured: np.ndarray,
    ) -> np.ndarray:
        if plan.dts.shape[0] < 2 or plan.q.shape[0] < 3 or plan.v.shape[0] < 3:
            raise ValueError("MPC plan needs at least three state nodes")
        if plan.q.shape[1] != self.joint_count + 7:
            raise ValueError("MPC q plan has an invalid shape")
        if plan.v.shape[1] != self.joint_count + 6:
            raise ValueError("MPC v plan has an invalid shape")
        if plan.tau.shape != (plan.q.shape[0], self.joint_count):
            raise ValueError("MPC torque plan has an invalid shape")
        if not all(
            np.all(np.isfinite(value))
            for value in (plan.dts, plan.q, plan.v, plan.a, plan.tau)
        ):
            raise ValueError("MPC plan contains NaN or Inf")
        if np.any(plan.dts[:2] <= 0.0):
            raise ValueError("MPC time steps must be positive")
        if not np.isfinite(current_time) or not np.isfinite(plan.measurement_time):
            raise ValueError("Controller times must be finite")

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
            (1.0 - alpha) * plan.q[segment, 7:]
            + alpha * plan.q[segment + 1, 7:]
        )
        v_des = (
            (1.0 - alpha) * plan.v[segment, 6:]
            + alpha * plan.v[segment + 1, 6:]
        )

        return self.pd_command(
            q_desired=q_des,
            v_desired=v_des,
            q_measured=q_measured,
            v_measured=v_measured,
            tau_feedforward=tau_ff,
        )
