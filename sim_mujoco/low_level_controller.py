from __future__ import annotations

import numpy as np

from sim_mujoco.mpc_runtime import MPCPlan


class LowLevelController:
    """Joint-space torque controller used between MPC updates.

    The controller follows the interpolation used in the paper:

        tau_ff(t) = linear interpolation of neighboring torque nodes
        q_des(t)  = q_k + v_k * dt
        v_des(t)  = v_k + a_k * dt

    A joint-space PD term is added before torque saturation.
    """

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

    def pd_command(
        self,
        q_des: np.ndarray,
        v_des: np.ndarray,
        q: np.ndarray,
        v: np.ndarray,
        tau_ff: np.ndarray | None = None,
    ) -> np.ndarray:
        if tau_ff is None:
            tau_ff = np.zeros_like(q)

        tau = tau_ff + self.kp * (q_des - q) + self.kd * (v_des - v)
        return np.clip(tau, self.torque_min, self.torque_max)

    def command(
        self,
        plan: MPCPlan,
        current_time: float,
        q: np.ndarray,
        v: np.ndarray,
    ) -> np.ndarray:
        """Interpolate the active MPC plan at the current simulation time."""

        age = max(0.0, current_time - plan.measurement_time)

        # The plan contains three or more nodes. Select the active interval and
        # hold the final interval when a new plan is late.
        interval_end_times = np.cumsum(plan.dts[: len(plan.q) - 1])
        segment = int(np.searchsorted(interval_end_times, age, side="right"))
        segment = min(segment, len(plan.q) - 2)

        segment_start = 0.0 if segment == 0 else interval_end_times[segment - 1]
        local_time = np.clip(age - segment_start, 0.0, plan.dts[segment])
        alpha = local_time / plan.dts[segment]

        tau_ff = (
            plan.tau[segment]
            + alpha * (plan.tau[segment + 1] - plan.tau[segment])
        )

        q_des = plan.q[segment, 7:] + plan.v[segment, 6:] * local_time
        v_des = plan.v[segment, 6:] + plan.a[segment, 6:] * local_time

        return self.pd_command(q_des, v_des, q, v, tau_ff)
