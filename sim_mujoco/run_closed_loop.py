from __future__ import annotations

import argparse
from collections import deque
from contextlib import nullcontext
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np

from sim_mujoco.low_level_controller import LowLevelController
from sim_mujoco.mpc_runtime import MPCPlan, WBMPCController
from sim_mujoco.mujoco_pin_adapter import MujocoPinocchioAdapter
from utils.robot import B2_Z1


MODEL_PATH = Path(__file__).resolve().parent / "models/b2_z1_scene.xml"

PHYSICS_PERIOD = 0.001
LOW_LEVEL_PERIOD = 0.002
MPC_PERIOD = 1.0 / 50.0


def activate_available_plan(
    pending: deque[MPCPlan],
    current_time: float,
    active: MPCPlan | None,
) -> MPCPlan | None:
    waiting: deque[MPCPlan] = deque()
    while pending:
        plan = pending.popleft()
        if plan.available_time <= current_time:
            active = plan
        else:
            waiting.append(plan)
    pending.extend(waiting)
    return active


def check_finite_state(data: mujoco.MjData) -> None:
    arrays = {
        "qpos": data.qpos,
        "qvel": data.qvel,
        "qacc": data.qacc,
        "ctrl": data.ctrl,
        "qfrc_applied": data.qfrc_applied,
    }
    invalid = [name for name, value in arrays.items() if not np.all(np.isfinite(value))]
    if invalid:
        raise FloatingPointError(f"MuJoCo state contains NaN or Inf in {invalid}")


def controller_gains(mode: str) -> tuple[np.ndarray, np.ndarray]:
    if mode == "pd":
        kp = np.array([120.0, 160.0, 160.0] * 4 + [40.0, 50.0, 40.0, 20.0])
        kd = np.array([4.0, 6.0, 6.0] * 4 + [3.0, 4.0, 3.0, 2.0])
    else:
        kp = np.array([20.0, 30.0, 30.0] * 4 + [10.0, 10.0, 10.0, 5.0])
        kd = np.array([2.0, 3.0, 3.0] * 4 + [2.0, 2.0, 2.0, 1.0])
    return kp, kd


def make_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="B2+Z1 MuJoCo closed-loop simulation")
    parser.add_argument("--model", type=Path, default=MODEL_PATH)
    parser.add_argument("--mode", choices=("pd", "mpc"), default="pd")
    parser.add_argument("--duration", type=float, default=2.0)
    parser.add_argument("--viewer", action="store_true", help="launch the passive viewer")
    parser.add_argument(
        "--delay-mode",
        choices=("none", "measured"),
        default="none",
        help="make MPC plans available immediately or after measured solve time",
    )
    parser.add_argument("--base-vx", type=float, default=0.2)
    parser.add_argument(
        "--disturbance",
        choices=("none", "kick", "force"),
        default="none",
    )
    parser.add_argument("--disturbance-time", type=float, default=1.0)
    parser.add_argument("--kick-velocity", type=float, default=0.5)
    parser.add_argument("--force-y", type=float, default=800.0)
    parser.add_argument("--force-duration", type=float, default=0.05)
    parser.add_argument("--log-period", type=float, default=0.5)
    return parser


def validate_args(args: argparse.Namespace) -> None:
    finite_values = (
        args.duration,
        args.base_vx,
        args.disturbance_time,
        args.kick_velocity,
        args.force_y,
        args.force_duration,
        args.log_period,
    )
    if not all(np.isfinite(value) for value in finite_values):
        raise ValueError("Simulation arguments must be finite")
    if args.duration <= 0.0 or args.force_duration < 0.0 or args.log_period <= 0.0:
        raise ValueError("duration/log-period must be positive and force-duration non-negative")


def run_simulation(args: argparse.Namespace) -> dict[str, float | int | str]:
    validate_args(args)
    mj_model = mujoco.MjModel.from_xml_path(str(args.model))
    if abs(mj_model.opt.timestep - PHYSICS_PERIOD) > 1e-12:
        raise RuntimeError(
            f"MJCF timestep is {mj_model.opt.timestep}, expected {PHYSICS_PERIOD}"
        )
    mj_data = mujoco.MjData(mj_model)

    mpc = WBMPCController() if args.mode == "mpc" else None
    robot = mpc.robot if mpc is not None else B2_Z1(
        reference_pose="standing_with_arm_up",
        arm_joints=4,
    )
    adapter = MujocoPinocchioAdapter(mj_model, mj_data, robot.model)
    adapter.set_pinocchio_state(robot.q0.copy(), np.zeros(robot.model.nv))

    actuator_min, actuator_max = adapter.torque_limits()
    effort_max = np.asarray(robot.joint_torque_max, dtype=float)
    torque_min = np.maximum(actuator_min, -effort_max)
    torque_max = np.minimum(actuator_max, effort_max)
    if np.any(torque_min >= torque_max):
        raise ValueError("MuJoCo and Pinocchio torque limits are inconsistent")
    kp, kd = controller_gains(args.mode)
    low_level = LowLevelController(torque_min, torque_max, kp, kd)
    q_nominal = robot.q0[7:].copy()
    v_nominal = np.zeros(robot.nj)

    pending_plans: deque[MPCPlan] = deque()
    active_plan: MPCPlan | None = None
    solve_times: list[float] = []
    if mpc is not None:
        mpc.set_targets(
            base_velocity=np.array([args.base_vx, 0.0, 0.0, 0.0, 0.0, 0.0]),
            arm_velocity=np.zeros(3),
            arm_force=np.zeros(3),
        )
        q, v = adapter.get_pinocchio_state()
        first_plan = mpc.solve(q, v, measurement_time=float(mj_data.time))
        solve_times.append(first_plan.solve_time)
        if args.delay_mode == "measured":
            first_plan.available_time = first_plan.measurement_time + first_plan.solve_time
            pending_plans.append(first_plan)
        else:
            active_plan = first_plan

    next_mpc_time = MPC_PERIOD
    next_low_level_time = 0.0
    next_render_time = 0.0
    next_log_time = 0.0
    kick_applied = False
    base_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base_id < 0:
        raise ValueError("MuJoCo body not found: base_link")

    viewer_context = (
        mujoco.viewer.launch_passive(mj_model, mj_data)
        if args.viewer
        else nullcontext(None)
    )
    wall_start = time.perf_counter()
    min_base_height = float(mj_data.qpos[adapter.root_qpos_adr + 2])
    target_steps = int(np.ceil(args.duration / PHYSICS_PERIOD - 1e-12))
    step_count = 0
    low_level_updates = 0

    with viewer_context as viewer:
        while step_count < target_steps and (viewer is None or viewer.is_running()):
            sim_time = float(mj_data.time)

            if mpc is not None and sim_time + 1e-12 >= next_mpc_time:
                q_measurement, v_measurement = adapter.get_pinocchio_state()
                new_plan = mpc.solve(q_measurement, v_measurement, sim_time)
                solve_times.append(new_plan.solve_time)
                if args.delay_mode == "measured":
                    new_plan.available_time = sim_time + new_plan.solve_time
                    pending_plans.append(new_plan)
                else:
                    active_plan = new_plan
                while next_mpc_time <= sim_time + 1e-12:
                    next_mpc_time += MPC_PERIOD

            active_plan = activate_available_plan(pending_plans, sim_time, active_plan)

            if sim_time + 1e-12 >= next_low_level_time:
                qj, vj = adapter.get_joint_state()
                if active_plan is None:
                    tau = low_level.pd_command(q_nominal, v_nominal, qj, vj)
                else:
                    tau = low_level.command(active_plan, sim_time, qj, vj)
                adapter.set_joint_torques(tau)
                low_level_updates += 1
                while next_low_level_time <= sim_time + 1e-12:
                    next_low_level_time += LOW_LEVEL_PERIOD

            mj_data.qfrc_applied[:] = 0.0
            if (
                args.disturbance == "kick"
                and not kick_applied
                and sim_time + 1e-12 >= args.disturbance_time
            ):
                mj_data.qvel[adapter.root_qvel_adr + 1] += args.kick_velocity
                kick_applied = True
            if (
                args.disturbance == "force"
                and args.disturbance_time <= sim_time
                < args.disturbance_time + args.force_duration
            ):
                mujoco.mj_applyFT(
                    mj_model,
                    mj_data,
                    np.array([0.0, args.force_y, 0.0]),
                    np.zeros(3),
                    mj_data.xpos[base_id].copy(),
                    base_id,
                    mj_data.qfrc_applied,
                )

            check_finite_state(mj_data)
            mujoco.mj_step(mj_model, mj_data)
            step_count += 1
            check_finite_state(mj_data)
            min_base_height = min(
                min_base_height,
                float(mj_data.qpos[adapter.root_qpos_adr + 2]),
            )

            if sim_time + 1e-12 >= next_log_time:
                latest_ms = 1000.0 * solve_times[-1] if solve_times else 0.0
                print(
                    f"t={sim_time:.3f} mode={args.mode} "
                    f"base_z={mj_data.qpos[adapter.root_qpos_adr + 2]:.3f} "
                    f"solve={latest_ms:.2f}ms"
                )
                next_log_time += args.log_period

            if viewer is not None and mj_data.time + 1e-12 >= next_render_time:
                viewer.sync()
                next_render_time += 1.0 / 60.0
                remaining = wall_start + float(mj_data.time) - time.perf_counter()
                if remaining > 0.0:
                    time.sleep(min(remaining, 0.05))

    if viewer is not None:
        # launch_passive closes its render thread asynchronously on Linux.
        time.sleep(0.1)

    result: dict[str, float | int | str] = {
        "mode": args.mode,
        "sim_time": float(mj_data.time),
        "stepss": step_count,
        "low_level_updates": low_level_updates,
        "min_base_height": min_base_height,
        "mpc_solves": len(solve_times),
        "max_solve_time": max(solve_times, default=0.0),
    }
    print(
        "completed "
        f"mode={result['mode']} sim_time={result['sim_time']:.3f}s "
        f"steps={result['steps']} low_level={result['low_level_updates']} "
        f"min_base_z={result['min_base_height']:.3f} "
        f"mpc_solves={result['mpc_solves']} "
        f"max_solve={1000.0 * result['max_solve_time']:.2f}ms"
    )
    return result


def main() -> None:
    run_simulation(make_parser().parse_args())


if __name__ == "__main__":
    main()
