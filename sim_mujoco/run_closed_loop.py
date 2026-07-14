# sim_mujoco/run_closed_loop.py

from __future__ import annotations

import time
from collections import deque

import mujoco
import mujoco.viewer
import numpy as np

from sim_mujoco.low_level_controller import LowLevelController
from sim_mujoco.mpc_runtime import MPCPlan, WBMPCController
from sim_mujoco.mujoco_pin_adapter import MujocoPinocchioAdapter


MODEL_PATH = "sim_mujoco/models/b2_z1_scene.xml"

PHYSICS_PERIOD = 0.001
LOW_LEVEL_PERIOD = 0.002
MPC_PERIOD = 1.0 / 80.0

SIM_DURATION = 20.0
SIMULATE_SOLVE_DELAY = True


def activate_available_plan(
    pending: deque[MPCPlan],
    current_time: float,
    active: MPCPlan | None,
) -> MPCPlan | None:
    while pending and pending[0].available_time <= current_time:
        active = pending.popleft()

    return active


def main() -> None:
    mj_model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    mj_data = mujoco.MjData(mj_model)

    if abs(mj_model.opt.timestep - PHYSICS_PERIOD) > 1e-12:
        raise RuntimeError(
            f"MJCF timestep is {mj_model.opt.timestep}, "
            f"expected {PHYSICS_PERIOD}"
        )

    mpc = WBMPCController()

    adapter = MujocoPinocchioAdapter(
        mj_model,
        mj_data,
        mpc.robot.model,
        root_joint_name="root",
    )

    # 用 Pinocchio nominal configuration 初始化 MuJoCo
    q0 = mpc.robot.q0.copy()
    v0 = np.zeros(mpc.robot.model.nv)

    adapter.set_pinocchio_state(q0, v0)

    torque_max = np.asarray(
        mpc.robot.joint_torque_max,
        dtype=float,
    )

    low_level = LowLevelController(
        torque_min=-torque_max,
        torque_max=torque_max,
        kp=np.zeros(mpc.robot.nj),
        kd=np.full(mpc.robot.nj, 5.0),
    )

    # 示例命令：0.2 m/s 前进
    mpc.set_targets(
        base_velocity=np.array([0.2, 0, 0, 0, 0, 0]),
        arm_velocity=np.zeros(3),
        arm_force=np.zeros(3),
    )

    pending_plans: deque[MPCPlan] = deque()
    active_plan: MPCPlan | None = None

    next_mpc_time = 0.0
    next_low_level_time = 0.0
    next_render_time = 0.0

    # 第一个解立即启用，避免机器人启动阶段没有控制。
    q, v = adapter.get_pinocchio_state()

    first_plan = mpc.solve(
        q,
        v,
        measurement_time=float(mj_data.time),
    )
    first_plan.available_time = float(mj_data.time)
    active_plan = first_plan

    with mujoco.viewer.launch_passive(
        mj_model,
        mj_data,
    ) as viewer:
        while (
            viewer.is_running()
            and mj_data.time < SIM_DURATION
        ):
            sim_time = float(mj_data.time)

            # ---------------------------------------------
            # 80 Hz MPC
            # ---------------------------------------------
            if sim_time + 1e-12 >= next_mpc_time:
                q_measurement, v_measurement = (
                    adapter.get_pinocchio_state()
                )

                measurement_time = sim_time

                solve_start = time.perf_counter()

                new_plan = mpc.solve(
                    q_measurement,
                    v_measurement,
                    measurement_time=measurement_time,
                )

                solve_duration = (
                    time.perf_counter() - solve_start
                )

                new_plan.solve_time = solve_duration

                if SIMULATE_SOLVE_DELAY:
                    new_plan.available_time = (
                        measurement_time + solve_duration
                    )
                else:
                    new_plan.available_time = measurement_time

                pending_plans.append(new_plan)

                print(
                    f"t={measurement_time:.3f}, "
                    f"solve={1000*solve_duration:.2f} ms"
                )

                # 防止浮点误差累计
                while next_mpc_time <= sim_time + 1e-12:
                    next_mpc_time += MPC_PERIOD

            active_plan = activate_available_plan(
                pending_plans,
                sim_time,
                active_plan,
            )

            # ---------------------------------------------
            # 500 Hz low-level interpolation and PD
            # ---------------------------------------------
            if (
                active_plan is not None
                and sim_time + 1e-12 >= next_low_level_time
            ):
                qj, vj = adapter.get_joint_state()

                tau = low_level.command(
                    plan=active_plan,
                    current_time=sim_time,
                    q_measured=qj,
                    v_measured=vj,
                )

                adapter.set_joint_torques(tau)

                while (
                    next_low_level_time
                    <= sim_time + 1e-12
                ):
                    next_low_level_time += LOW_LEVEL_PERIOD

            # ---------------------------------------------
            # External disturbance
            # ---------------------------------------------
            mj_data.qfrc_applied[:] = 0.0

            # 例：5.0~5.05 秒向 base 施加横向脉冲
            if 5.0 <= sim_time < 5.05:
                base_id = mujoco.mj_name2id(
                    mj_model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    "base_link",
                )

                force_world = np.array([0.0, 1100.0, 0.0])
                torque_world = np.zeros(3)
                application_point = (
                    mj_data.xpos[base_id].copy()
                )

                mujoco.mj_applyFT(
                    mj_model,
                    mj_data,
                    force_world,
                    torque_world,
                    application_point,
                    base_id,
                    mj_data.qfrc_applied,
                )

            # ---------------------------------------------
            # Physics
            # ---------------------------------------------
            mujoco.mj_step(mj_model, mj_data)

            # Viewer 不需要 1 kHz 刷新
            if mj_data.time >= next_render_time:
                viewer.sync()
                next_render_time += 1.0 / 60.0


if __name__ == "__main__":
    main()