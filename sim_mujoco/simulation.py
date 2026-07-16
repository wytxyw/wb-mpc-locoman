from __future__ import annotations

from contextlib import nullcontext
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np

from sim_mujoco.low_level_controller import LowLevelController
from sim_mujoco.mpc_runtime import MPCPlan, WBMPCController
from sim_mujoco.mujoco_pin_adapter import MujocoPinocchioAdapter


def activate_latest_plan(
    pending: list[MPCPlan],
    current_time: float,
    active: MPCPlan | None,
) -> MPCPlan | None:
    """Activate the newest plan whose simulated solve delay has elapsed."""

    ready = [plan for plan in pending if plan.available_time <= current_time]
    pending[:] = [plan for plan in pending if plan.available_time > current_time]

    if ready:
        newest = max(ready, key=lambda plan: plan.measurement_time)
        if active is None or newest.measurement_time > active.measurement_time:
            active = newest

    if active is not None:
        pending[:] = [
            plan for plan in pending
            if plan.measurement_time > active.measurement_time
        ]

    return active


def run_simulation(
    *,
    model_path: Path,
    robot,
    mpc: WBMPCController | None,
    control_mode: str,
    physics_period: float,
    low_level_period: float,
    mpc_period: float,
    mpc_loops: int,
    kp: np.ndarray,
    kd: np.ndarray,
    delay_mode: str,
    viewer_enabled: bool,
    disturbance: str,
    disturbance_time: float,
    kick_velocity: float,
    force_y: float,
    force_duration: float,
    log_period: float,
) -> tuple[dict, dict[str, list]]:
    """Run the MuJoCo closed loop with 1 kHz physics and multi-rate control."""

    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    model.opt.timestep = physics_period

    adapter = MujocoPinocchioAdapter(model, data, robot.model)
    adapter.set_pinocchio_state(robot.q0.copy(), np.zeros(robot.nv))

    actuator_min, actuator_max = adapter.torque_limits()
    effort_max = np.asarray(robot.joint_torque_max)
    torque_min = np.maximum(actuator_min, -effort_max)
    torque_max = np.minimum(actuator_max, effort_max)
    low_level = LowLevelController(torque_min, torque_max, kp, kd)

    q_nominal = robot.q0[7:].copy()
    v_nominal = np.zeros(robot.nj)

    pending_plans: list[MPCPlan] = []
    active_plan = None
    solver_free_time = 0.0

    log = {
        "time": [],
        "q": [],
        "v": [],
        "tau": [],
        "base_height": [],
        "plan_age": [],
        "solve_measurement_time": [],
        "solve_time": [],
        "constraint_violation": [],
    }

    if mpc is not None:
        q, v = adapter.get_pinocchio_state()
        first_plan = mpc.solve(q, v, measurement_time=float(data.time))
        log["solve_measurement_time"].append(first_plan.measurement_time)
        log["solve_time"].append(first_plan.solve_time)
        log["constraint_violation"].append(first_plan.constraint_violation)

        if delay_mode == "measured":
            first_plan.available_time += first_plan.solve_time
            solver_free_time = first_plan.available_time
            pending_plans.append(first_plan)
        else:
            active_plan = first_plan

    next_mpc_time = mpc_period
    next_low_level_time = 0.0
    next_render_time = 0.0
    next_log_time = 0.0
    simulation_time = mpc_loops * mpc_period
    target_steps = int(np.ceil(simulation_time / physics_period))

    base_id = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
    )
    kick_applied = False
    tau = np.zeros(robot.nj)

    viewer_context = (
        mujoco.viewer.launch_passive(model, data)
        if viewer_enabled else nullcontext(None)
    )
    wall_start = time.perf_counter()

    with viewer_context as viewer:
        for _ in range(target_steps):
            if viewer is not None and not viewer.is_running():
                break

            sim_time = float(data.time)

            # Delay mode emulates one solver process. A new problem is not
            # launched while the previous solve would still be running.
            if mpc is not None and sim_time >= next_mpc_time - 1e-12:
                if delay_mode == "none" or sim_time >= solver_free_time:
                    q, v = adapter.get_pinocchio_state()
                    plan = mpc.solve(q, v, sim_time)
                    log["solve_measurement_time"].append(plan.measurement_time)
                    log["solve_time"].append(plan.solve_time)
                    log["constraint_violation"].append(
                        plan.constraint_violation
                    )

                    if delay_mode == "measured":
                        plan.available_time += plan.solve_time
                        solver_free_time = plan.available_time
                        pending_plans.append(plan)
                    else:
                        active_plan = plan

                while next_mpc_time <= sim_time + 1e-12:
                    next_mpc_time += mpc_period

            active_plan = activate_latest_plan(
                pending_plans, sim_time, active_plan
            )

            if sim_time >= next_low_level_time - 1e-12:
                qj, vj = adapter.get_joint_state()
                if control_mode == "mpc" and active_plan is not None:
                    tau = low_level.command(active_plan, sim_time, qj, vj)
                else:
                    tau = low_level.pd_command(
                        q_nominal, v_nominal, qj, vj
                    )
                adapter.set_joint_torques(tau)

                log["time"].append(sim_time)
                log["q"].append(qj.copy())
                log["v"].append(vj.copy())
                log["tau"].append(tau.copy())
                log["base_height"].append(data.qpos[adapter.root_q + 2])
                log["plan_age"].append(
                    np.nan if active_plan is None
                    else sim_time - active_plan.measurement_time
                )

                while next_low_level_time <= sim_time + 1e-12:
                    next_low_level_time += low_level_period

            data.qfrc_applied[:] = 0.0
            if (
                disturbance == "kick"
                and not kick_applied
                and sim_time >= disturbance_time
            ):
                data.qvel[adapter.root_v + 1] += kick_velocity
                kick_applied = True

            if (
                disturbance == "force"
                and disturbance_time <= sim_time
                < disturbance_time + force_duration
            ):
                mujoco.mj_applyFT(
                    model,
                    data,
                    np.array([0.0, force_y, 0.0]),
                    np.zeros(3),
                    data.xpos[base_id].copy(),
                    base_id,
                    data.qfrc_applied,
                )

            mujoco.mj_step(model, data)

            if sim_time >= next_log_time - 1e-12:
                solve_ms = 1000.0 * log["solve_time"][-1] if log["solve_time"] else 0.0
                cv = log["constraint_violation"][-1] if log["constraint_violation"] else 0.0
                print(
                    f"t={sim_time:6.3f}  "
                    f"base_z={data.qpos[adapter.root_q + 2]:.3f}  "
                    f"solve={solve_ms:6.2f} ms  cv={cv:.2e}"
                )
                next_log_time += log_period

            if viewer is not None and data.time >= next_render_time - 1e-12:
                viewer.sync()
                next_render_time += 1.0 / 60.0
                sleep_time = wall_start + float(data.time) - time.perf_counter()
                if sleep_time > 0.0:
                    time.sleep(sleep_time)

    solve_times = np.asarray(log["solve_time"])
    result = {
        "mode": control_mode,
        "sim_time": float(data.time),
        "steps": int(round(data.time / physics_period)),
        "min_base_height": float(np.min(log["base_height"])),
        "mpc_solves": len(solve_times),
        "mean_solve_time": float(np.mean(solve_times)) if len(solve_times) else 0.0,
        "max_solve_time": float(np.max(solve_times)) if len(solve_times) else 0.0,
        "max_constraint_violation": float(np.max(log["constraint_violation"]))
        if log["constraint_violation"] else 0.0,
    }

    print("\n************** SIMULATION STATS **************")
    print(f"Simulation time:       {result['sim_time']:.3f} s")
    print(f"Physics steps:         {result['steps']}")
    print(f"Minimum base height:   {result['min_base_height']:.3f} m")
    print(f"MPC solves:            {result['mpc_solves']}")
    print(f"Mean solve time:       {1e3 * result['mean_solve_time']:.2f} ms")
    print(f"Maximum solve time:    {1e3 * result['max_solve_time']:.2f} ms")
    print(f"Maximum constraint CV: {result['max_constraint_violation']:.2e}")

    return result, log
