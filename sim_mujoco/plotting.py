from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np


def plot_simulation(
    log: dict[str, list],
    joint_names: list[str],
    *,
    mpc_period: float,
    low_level_period: float,
    physics_period: float,
) -> None:
    """Plot trajectories and wall-clock timing of the control pipeline."""

    control_time = np.asarray(log["time"])
    q = np.asarray(log["q"])
    v = np.asarray(log["v"])
    tau = np.asarray(log["tau"])

    fig, axes = plt.subplots(3, 1, figsize=(11, 11), sharex=True)
    for joint, name in enumerate(joint_names):
        axes[0].plot(control_time, q[:, joint], label=name)
        axes[1].plot(control_time, v[:, joint], label=name)
        axes[2].plot(control_time, tau[:, joint], label=name)

    axes[0].set_ylabel("q [rad]")
    axes[1].set_ylabel("v [rad/s]")
    axes[2].set_ylabel("tau [Nm]")
    axes[2].set_xlabel("simulation time [s]")
    axes[0].set_title("MuJoCo joint trajectories")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="center right")
    fig.tight_layout(rect=[0, 0, 0.88, 1])

    if log["solver_time"]:
        measurement_time = np.asarray(log["solve_measurement_time"])

        plt.figure(figsize=(10, 5))
        plt.plot(
            measurement_time,
            1e3 * np.asarray(log["solver_time"]),
            label="compiled solver call",
        )
        plt.plot(
            measurement_time,
            1e3 * np.asarray(log["mpc_total_runtime"]),
            label="MPC total runtime",
        )
        plt.plot(
            measurement_time,
            1e3 * np.asarray(log["measurement_to_ready"]),
            label="measurement to ready",
        )
        plt.axhline(1e3 * mpc_period, linestyle="--", label="MPC period")
        plt.xlabel("state measurement time [s]")
        plt.ylabel("wall time [ms]")
        plt.title("MPC timing and deadline")
        plt.legend()
        plt.tight_layout()

        stage_names = [
            "parameter_update_time",
            "parameter_pack_time",
            "solver_time",
            "solution_unpack_time",
            "constraint_check_time",
            "retract_time",
            "plan_extraction_time",
        ]
        means = [1e3 * np.mean(log[name]) for name in stage_names]
        labels = [name.replace("_time", "") for name in stage_names]

        plt.figure(figsize=(10, 5))
        plt.bar(labels, means)
        plt.ylabel("mean wall time [ms]")
        plt.title("Mean MPC runtime breakdown")
        plt.xticks(rotation=30, ha="right")
        plt.tight_layout()

    if log["measurement_to_apply"]:
        plt.figure(figsize=(10, 4))
        plt.plot(
            np.asarray(log["plan_apply_time"]),
            1e3 * np.asarray(log["measurement_to_apply"]),
            label="measurement to first command",
        )
        plt.plot(
            np.asarray(log["plan_apply_time"]),
            1e3 * np.asarray(log["ready_to_apply"]),
            label="ready to first command",
        )
        plt.axhline(1e3 * mpc_period, linestyle="--", label="MPC period")
        plt.xlabel("plan first-application time [s]")
        plt.ylabel("latency [ms]")
        plt.title("End-to-end MPC command latency")
        plt.legend()
        plt.tight_layout()

    plt.figure(figsize=(10, 5))
    plt.plot(
        control_time,
        1e6 * np.asarray(log["low_level_compute_time"]),
        label="low-level compute",
    )
    plt.axhline(1e6 * low_level_period, linestyle="--", label="500 Hz budget")
    plt.xlabel("simulation time [s]")
    plt.ylabel("wall time [us]")
    plt.title("Low-level control computation")
    plt.legend()
    plt.tight_layout()

    plt.figure(figsize=(10, 5))
    plt.plot(
        control_time,
        1e3 * np.asarray(log["low_level_wall_period"]),
        label="actual wall period",
    )
    plt.axhline(1e3 * low_level_period, linestyle="--", label="target period")
    plt.xlabel("simulation time [s]")
    plt.ylabel("period [ms]")
    plt.title("Low-level scheduling jitter")
    plt.legend()
    plt.tight_layout()

    plt.figure(figsize=(10, 4))
    plt.plot(
        np.asarray(log["physics_time"]),
        1e6 * np.asarray(log["physics_step_time"]),
    )
    plt.axhline(1e6 * physics_period, linestyle="--", label="physics period")
    plt.xlabel("simulation time [s]")
    plt.ylabel("mj_step wall time [us]")
    plt.title("MuJoCo integration cost")
    plt.legend()
    plt.tight_layout()

    plt.show()
