from __future__ import annotations

from contextlib import nullcontext
from pathlib import Path
import time

import mujoco
import mujoco.viewer
import numpy as np

from sim_mujoco.low_level_controller import LowLevelController
from sim_mujoco.mpc_runtime import MPCPlan, WBMPCController
from sim_mujoco.mpc_worker import MPCWorker
from sim_mujoco.mujoco_pin_adapter import MujocoPinocchioAdapter


def _append_plan_timing(log: dict[str, list], plan: MPCPlan) -> None:
    timing = plan.timing
    log["mpc_sequence"].append(plan.sequence)
    log["solve_measurement_time"].append(plan.measurement_time)
    log["mpc_queue_delay"].append(timing.queue_delay)
    log["parameter_update_time"].append(timing.parameter_update_time)
    log["parameter_pack_time"].append(timing.parameter_pack_time)
    log["solver_time"].append(timing.solver_time)
    log["solution_unpack_time"].append(timing.solution_unpack_time)
    log["constraint_check_time"].append(timing.constraint_check_time)
    log["retract_time"].append(timing.retract_time)
    log["plan_extraction_time"].append(timing.plan_extraction_time)
    log["mpc_total_runtime"].append(timing.total_runtime)
    log["measurement_to_ready"].append(timing.measurement_to_ready)
    log["constraint_violation"].append(plan.constraint_violation)


def _timing_stats(values: list[float], warmup: int = 0) -> dict[str, float]:
    data = np.asarray(values, dtype=float)
    data = data[np.isfinite(data)]
    if warmup:
        data = data[warmup:]
    if data.size == 0:
        return {"mean": 0.0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    return {
        "mean": float(np.mean(data)),
        "p50": float(np.percentile(data, 50)),
        "p95": float(np.percentile(data, 95)),
        "p99": float(np.percentile(data, 99)),
        "max": float(np.max(data)),
    }


def _finite_max(values: list[float]) -> float:
    data = np.asarray(values, dtype=float)
    data = data[np.isfinite(data)]
    return float(np.max(data)) if data.size else 0.0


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
    mpc_execution: str,
    realtime: bool,
    viewer_enabled: bool,
    render_period: float,
    viewer_state_only: bool,
    disturbance: str,
    disturbance_time: float,
    kick_velocity: float,
    force_y: float,
    force_duration: float,
    log_period: float,
    timing_warmup_solves: int,
) -> tuple[dict, dict[str, list]]:
    """Run the MuJoCo closed loop and measure control-path wall times.

    mpc_execution="blocking" runs MPC in the simulation thread. This exposes
    exactly how a blocking optimizer interrupts physics and low-level control.

    mpc_execution="threaded" uses one worker and a latest-state queue. This is
    closer to a robot architecture: physics/low-level control continue while a
    single stateful MPC solver runs sequentially in another thread.
    """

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
    active_plan: MPCPlan | None = None
    applied_sequences: set[int] = set()

    worker = None
    if mpc is not None and mpc_execution == "threaded":
        worker = MPCWorker(mpc)

    log: dict[str, list] = {
        # Low-level trajectories.
        "time": [],
        "wall_time": [],
        "q": [],
        "v": [],
        "tau": [],
        "base_height": [],
        "plan_age": [],
        "plan_wall_age": [],

        # Low-level timing.
        "low_level_state_read_time": [],
        "low_level_command_time": [],
        "actuator_write_time": [],
        "low_level_compute_time": [],
        "low_level_wall_period": [],
        "low_level_jitter": [],
        "low_level_lateness": [],

        # MuJoCo and visualization timing.
        "physics_time": [],
        "physics_step_time": [],
        "viewer_sync_time": [],
        "loop_compute_time": [],
        "realtime_lag": [],
        "sleep_time": [],

        # MPC request and result timing.
        "mpc_request_time": [],
        "mpc_state_read_time": [],
        "mpc_sequence": [],
        "solve_measurement_time": [],
        "mpc_queue_delay": [],
        "parameter_update_time": [],
        "parameter_pack_time": [],
        "solver_time": [],
        "solution_unpack_time": [],
        "constraint_check_time": [],
        "retract_time": [],
        "plan_extraction_time": [],
        "mpc_total_runtime": [],
        "measurement_to_ready": [],
        "constraint_violation": [],

        # First low-level application of each completed plan.
        "plan_apply_sequence": [],
        "plan_apply_time": [],
        "measurement_to_apply": [],
        "ready_to_apply": [],
        "apply_plan_age": [],
    }

    next_mpc_time = 0.0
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

    mpc_schedule_skips = 0
    low_level_schedule_skips = 0
    last_low_level_wall_time: float | None = None

    viewer_context = (
        mujoco.viewer.launch_passive(model, data)
        if viewer_enabled else nullcontext(None)
    )

    wall_start = time.perf_counter()
    wall_end = wall_start

    try:
        with viewer_context as viewer:
            for _ in range(target_steps):
                loop_start = time.perf_counter()

                if viewer is not None and not viewer.is_running():
                    break

                sim_time = float(data.time)

                # Collect a completed asynchronous plan. The next low-level tick
                # is the first time at which this plan can affect the robot.
                if worker is not None:
                    completed_plan = worker.poll()
                    if completed_plan is not None:
                        _append_plan_timing(log, completed_plan)
                        if (
                            active_plan is None
                            or completed_plan.measurement_time
                            > active_plan.measurement_time
                        ):
                            active_plan = completed_plan

                # Sample the newest state at the MPC rate.
                if mpc is not None and sim_time >= next_mpc_time - 1e-12:
                    due = int((sim_time - next_mpc_time) // mpc_period) + 1
                    mpc_schedule_skips += max(0, due - 1)
                    next_mpc_time += due * mpc_period

                    measurement_wall_time = time.perf_counter()
                    stage_start = measurement_wall_time
                    q, v = adapter.get_pinocchio_state()
                    state_read_time = time.perf_counter() - stage_start

                    log["mpc_request_time"].append(sim_time)
                    log["mpc_state_read_time"].append(state_read_time)

                    if worker is not None:
                        worker.submit(q, v, sim_time, measurement_wall_time)
                    else:
                        request_wall_time = time.perf_counter()
                        plan = mpc.solve(
                            q,
                            v,
                            sim_time,
                            measurement_wall_time,
                            request_wall_time,
                        )
                        _append_plan_timing(log, plan)
                        active_plan = plan

                # The 500 Hz path that would run on the robot control computer.
                if sim_time >= next_low_level_time - 1e-12:
                    scheduled_low_level_time = next_low_level_time
                    due = int(
                        (sim_time - next_low_level_time) // low_level_period
                    ) + 1
                    low_level_schedule_skips += max(0, due - 1)
                    next_low_level_time += due * low_level_period

                    control_start = time.perf_counter()
                    expected_wall_time = wall_start + scheduled_low_level_time

                    stage_start = time.perf_counter()
                    qj, vj = adapter.get_joint_state()
                    state_read_time = time.perf_counter() - stage_start

                    stage_start = time.perf_counter()
                    if control_mode == "mpc" and active_plan is not None:
                        tau = low_level.command(active_plan, sim_time, qj, vj)
                    else:
                        tau = low_level.pd_command(
                            q_nominal, v_nominal, qj, vj
                        )
                    command_time = time.perf_counter() - stage_start

                    stage_start = time.perf_counter()
                    adapter.set_joint_torques(tau)
                    actuator_write_time = time.perf_counter() - stage_start
                    control_end = time.perf_counter()

                    wall_period = np.nan
                    if last_low_level_wall_time is not None:
                        wall_period = control_start - last_low_level_wall_time
                    last_low_level_wall_time = control_start

                    log["time"].append(sim_time)
                    log["wall_time"].append(control_start - wall_start)
                    log["q"].append(qj.copy())
                    log["v"].append(vj.copy())
                    log["tau"].append(tau.copy())
                    log["base_height"].append(data.qpos[adapter.root_q + 2])
                    log["plan_age"].append(
                        np.nan if active_plan is None
                        else sim_time - active_plan.measurement_time
                    )
                    log["plan_wall_age"].append(
                        np.nan if active_plan is None
                        else control_start
                        - active_plan.timing.measurement_wall_time
                    )
                    log["low_level_state_read_time"].append(state_read_time)
                    log["low_level_command_time"].append(command_time)
                    log["actuator_write_time"].append(actuator_write_time)
                    log["low_level_compute_time"].append(
                        control_end - control_start
                    )
                    log["low_level_wall_period"].append(wall_period)
                    log["low_level_jitter"].append(
                        np.nan if not np.isfinite(wall_period)
                        else wall_period - low_level_period
                    )
                    log["low_level_lateness"].append(
                        control_start - expected_wall_time
                    )

                    if (
                        active_plan is not None
                        and active_plan.sequence not in applied_sequences
                    ):
                        applied_sequences.add(active_plan.sequence)
                        log["plan_apply_sequence"].append(active_plan.sequence)
                        log["plan_apply_time"].append(sim_time)
                        log["measurement_to_apply"].append(
                            control_start
                            - active_plan.timing.measurement_wall_time
                        )
                        log["ready_to_apply"].append(
                            control_start - active_plan.timing.ready_wall_time
                        )
                        log["apply_plan_age"].append(
                            sim_time - active_plan.measurement_time
                        )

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

                stage_start = time.perf_counter()
                mujoco.mj_step(model, data)
                physics_step_time = time.perf_counter() - stage_start
                log["physics_time"].append(float(data.time))
                log["physics_step_time"].append(physics_step_time)

                viewer_sync_time = 0.0
                if viewer is not None and data.time >= next_render_time - 1e-12:
                    stage_start = time.perf_counter()
                    if viewer_state_only:
                        viewer.sync(state_only=True)
                    else:
                        viewer.sync()
                    viewer_sync_time = time.perf_counter() - stage_start
                    next_render_time += render_period
                log["viewer_sync_time"].append(viewer_sync_time)

                if sim_time >= next_log_time - 1e-12:
                    solver_ms = (
                        1e3 * log["solver_time"][-1]
                        if log["solver_time"] else 0.0
                    )
                    total_ms = (
                        1e3 * log["mpc_total_runtime"][-1]
                        if log["mpc_total_runtime"] else 0.0
                    )
                    latency_ms = (
                        1e3 * log["measurement_to_apply"][-1]
                        if log["measurement_to_apply"] else 0.0
                    )
                    print(
                        f"t={sim_time:6.3f}  "
                        f"base_z={data.qpos[adapter.root_q + 2]:.3f}  "
                        f"solver={solver_ms:6.2f} ms  "
                        f"mpc_total={total_ms:6.2f} ms  "
                        f"apply_latency={latency_ms:6.2f} ms"
                    )
                    next_log_time += log_period

                loop_compute_end = time.perf_counter()
                target_wall_time = wall_start + float(data.time)
                realtime_lag = loop_compute_end - target_wall_time
                sleep_time = 0.0
                if realtime and realtime_lag < 0.0:
                    sleep_time = -realtime_lag
                    time.sleep(sleep_time)

                log["loop_compute_time"].append(
                    loop_compute_end - loop_start
                )
                log["realtime_lag"].append(realtime_lag)
                log["sleep_time"].append(sleep_time)

            wall_end = time.perf_counter()
    finally:
        if worker is not None:
            worker.close()

    solver_stats = _timing_stats(
        log["solver_time"], timing_warmup_solves
    )
    mpc_runtime_stats = _timing_stats(
        log["mpc_total_runtime"], timing_warmup_solves
    )
    ready_stats = _timing_stats(
        log["measurement_to_ready"], timing_warmup_solves
    )
    apply_stats = _timing_stats(
        log["measurement_to_apply"], timing_warmup_solves
    )
    low_level_stats = _timing_stats(log["low_level_compute_time"])
    low_level_period_stats = _timing_stats(log["low_level_wall_period"])
    physics_stats = _timing_stats(log["physics_step_time"])

    completed_solves = len(log["solver_time"])
    solver_deadline_misses = int(np.sum(
        np.asarray(log["solver_time"]) > mpc_period
    ))
    mpc_deadline_misses = int(np.sum(
        np.asarray(log["measurement_to_ready"]) > mpc_period
    ))
    apply_deadline_misses = int(np.sum(
        np.asarray(log["measurement_to_apply"]) > mpc_period
    ))
    low_level_compute_misses = int(np.sum(
        np.asarray(log["low_level_compute_time"]) > low_level_period
    ))
    low_level_period_misses = int(np.sum(
        np.asarray(log["low_level_wall_period"])[1:]
        > 1.1 * low_level_period
    ))
    physics_step_misses = int(np.sum(
        np.asarray(log["physics_step_time"]) > physics_period
    ))

    requests = len(log["mpc_request_time"])
    submitted_solves = completed_solves
    replaced_requests = 0
    if worker is not None:
        requests = worker.requests
        submitted_solves = worker.submitted_solves
        replaced_requests = worker.replaced_requests

    wall_duration = wall_end - wall_start
    result = {
        "mode": control_mode,
        "mpc_execution": mpc_execution,
        "sim_time": float(data.time),
        "wall_time": wall_duration,
        "real_time_factor": float(data.time) / wall_duration,
        "steps": int(round(data.time / physics_period)),
        "min_base_height": float(np.min(log["base_height"])),

        "mpc_requests": requests,
        "mpc_submitted_solves": submitted_solves,
        "mpc_completed_solves": completed_solves,
        "mpc_replaced_requests": replaced_requests,
        "mpc_schedule_skips": mpc_schedule_skips,

        "solver_time": solver_stats,
        "mpc_total_runtime": mpc_runtime_stats,
        "measurement_to_ready": ready_stats,
        "measurement_to_apply": apply_stats,
        "solver_deadline_misses": solver_deadline_misses,
        "mpc_deadline_misses": mpc_deadline_misses,
        "apply_deadline_misses": apply_deadline_misses,

        "low_level_compute_time": low_level_stats,
        "low_level_wall_period": low_level_period_stats,
        "low_level_compute_misses": low_level_compute_misses,
        "low_level_period_misses": low_level_period_misses,
        "low_level_schedule_skips": low_level_schedule_skips,

        "physics_step_time": physics_stats,
        "physics_step_misses": physics_step_misses,
        "max_constraint_violation": _finite_max(
            log["constraint_violation"]
        ),
    }

    print("\n**************** REAL-TIME STATS ****************")
    print(f"Execution mode:               {mpc_execution}")
    print(f"Simulation / wall time:       {data.time:.3f} / {wall_duration:.3f} s")
    print(f"Real-time factor:             {result['real_time_factor']:.3f}")
    print(f"Minimum base height:          {result['min_base_height']:.3f} m")
    print()
    print(
        "MPC requests/submitted/completed/replaced: "
        f"{requests}/{submitted_solves}/{completed_solves}/{replaced_requests}"
    )
    print(
        "Solver time mean/p95/max:     "
        f"{1e3*solver_stats['mean']:.2f} / "
        f"{1e3*solver_stats['p95']:.2f} / "
        f"{1e3*solver_stats['max']:.2f} ms"
    )
    print(
        "MPC runtime mean/p95/max:     "
        f"{1e3*mpc_runtime_stats['mean']:.2f} / "
        f"{1e3*mpc_runtime_stats['p95']:.2f} / "
        f"{1e3*mpc_runtime_stats['max']:.2f} ms"
    )
    print(
        "Measurement->ready p95:      "
        f"{1e3*ready_stats['p95']:.2f} ms"
    )
    print(
        "Measurement->first command:  "
        f"mean={1e3*apply_stats['mean']:.2f} ms  "
        f"p95={1e3*apply_stats['p95']:.2f} ms"
    )
    print(
        "MPC deadline misses:          "
        f"solver={solver_deadline_misses}, "
        f"ready={mpc_deadline_misses}, "
        f"apply={apply_deadline_misses}"
    )
    print()
    print(
        "Low-level compute mean/p95:   "
        f"{1e6*low_level_stats['mean']:.1f} / "
        f"{1e6*low_level_stats['p95']:.1f} us"
    )
    print(
        "Low-level wall period p95:    "
        f"{1e3*low_level_period_stats['p95']:.3f} ms"
    )
    print(
        "Low-level misses:             "
        f"compute={low_level_compute_misses}, "
        f"wall-period={low_level_period_misses}"
    )
    print(
        "MuJoCo step mean/p95:         "
        f"{1e6*physics_stats['mean']:.1f} / "
        f"{1e6*physics_stats['p95']:.1f} us"
    )
    print(f"Maximum constraint violation: {result['max_constraint_violation']:.2e}")

    return result, log
