from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np


def plot_simulation(log: dict[str, list], joint_names: list[str]) -> None:
    """Plot joint states, commanded torques and MPC solve times."""

    time = np.asarray(log["time"])
    q = np.asarray(log["q"])
    v = np.asarray(log["v"])
    tau = np.asarray(log["tau"])

    fig, axes = plt.subplots(3, 1, figsize=(11, 11), sharex=True)

    for joint, name in enumerate(joint_names):
        axes[0].plot(time, q[:, joint], label=name)
        axes[1].plot(time, v[:, joint], label=name)
        axes[2].plot(time, tau[:, joint], label=name)

    axes[0].set_ylabel("q [rad]")
    axes[1].set_ylabel("v [rad/s]")
    axes[2].set_ylabel("tau [Nm]")
    axes[2].set_xlabel("simulation time [s]")
    axes[0].set_title("MuJoCo joint trajectories")

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="center right")
    fig.tight_layout(rect=[0, 0, 0.88, 1])

    if log["solve_time"]:
        plt.figure(figsize=(9, 4))
        plt.plot(
            1000.0 * np.asarray(log["solve_measurement_time"]),
            1000.0 * np.asarray(log["solve_time"]),
            marker=".",
        )
        plt.xlabel("measurement time [ms]")
        plt.ylabel("solve time [ms]")
        plt.title("MPC solve time")
        plt.tight_layout()

    plt.show()
