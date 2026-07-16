"""Closed-loop MuJoCo experiment for wb-mpc-locoman.

Edit the parameter block below in the same style as the original repository's
main.py, then run:

    python -m sim_mujoco.run_closed_loop
"""

from pathlib import Path

import numpy as np
import pinocchio as pin

from sim_mujoco.mpc_runtime import WBMPCController
from sim_mujoco.plotting import plot_simulation
from sim_mujoco.simulation import run_simulation
from utils.robot import B2_Z1


# =============================================================================
# Experiment parameters
# =============================================================================

# Robot params
robot = B2_Z1(reference_pose="standing_with_arm_up", arm_joints=4)
dynamics = "whole_body_rnea"  # see args.py for options

# Tracking targets
base_vel_des = np.array([0.1, 0, 0, 0, 0, 0])  # linear + angular velocity
arm_vel_des = np.array([0.1, 0, -0.2])          # EE velocity relative to base
arm_force_des = np.array([0, 0, 0])             # EE force in world frame

# OCP params
nodes = 14      # OCP nodes
tau_nodes = 3   # add torque limits for this many nodes
dt_min = 0.015  # first prediction time step
dt_max = 0.08   # final prediction time step

# Gait params
gait_type = "trot"              # "trot", "walk" or "stand"
gait_period = 0.8               # seconds
swing_height = 0.07             # meters
swing_vel_limits = [0.1, -0.2]  # meters/second

# Solver
solver = "fatrop"  # "fatrop", "ipopt" or "osqp"
warm_start = True
compile_solver = False
load_compiled_solver = "libsolver_function.so"  # e.g. "libsolver_function.so" in codegen/lib/

# MPC
mpc_period = 1.0 / 10.0  # seconds; paper experiments used 80 Hz
mpc_loops = 200
plan_nodes = 3           # nodes sent to the low-level interpolator

# MuJoCo
model_path = Path(__file__).resolve().parent / "models/b2_z1_scene.xml"
physics_period = 0.001   # 1 kHz
low_level_period = 0.002 # 500 Hz
control_mode = "mpc"     # "mpc" or nominal joint-space "pd"
delay_mode = "none"      # "none" or "measured"
viewer = True

# Low-level feedback gains
# Joint order: 12 leg joints followed by 4 arm joints.
kp_mpc = np.array([20.0, 30.0, 30.0] * 4 + [10.0, 10.0, 10.0, 5.0])
kd_mpc = np.array([2.0, 3.0, 3.0] * 4 + [2.0, 2.0, 2.0, 1.0])
kp_pd = np.array([120.0, 160.0, 160.0] * 4 + [40.0, 50.0, 40.0, 20.0])
kd_pd = np.array([4.0, 6.0, 6.0] * 4 + [3.0, 4.0, 3.0, 2.0])

# Disturbance experiment
disturbance = "none"  # "none", "kick" or "force"
disturbance_time = 1.0
kick_velocity = 0.5    # lateral base velocity impulse [m/s]
force_y = 800.0        # lateral force [N]
force_duration = 0.05  # seconds

# Debug
log_period = 0.5
plot = True  # plot joint positions, velocities, torques and solve time


# =============================================================================
# Experiment setup
# =============================================================================


def main() -> None:
    robot.set_gait_sequence(gait_type, gait_period)
    pin.computeAllTerms(
        robot.model,
        robot.data,
        robot.q0,
        np.zeros(robot.nv),
    )

    mpc = None
    if control_mode == "mpc":
        mpc = WBMPCController(
            robot=robot,
            dynamics=dynamics,
            base_vel_des=base_vel_des,
            arm_vel_des=arm_vel_des,
            arm_force_des=arm_force_des,
            nodes=nodes,
            tau_nodes=tau_nodes,
            dt_min=dt_min,
            dt_max=dt_max,
            swing_height=swing_height,
            swing_vel_limits=swing_vel_limits,
            solver=solver,
            warm_start=warm_start,
            compile_solver=compile_solver,
            load_compiled_solver=load_compiled_solver,
            plan_nodes=plan_nodes,
        )

    kp, kd = (kp_mpc, kd_mpc) if control_mode == "mpc" else (kp_pd, kd_pd)

    _, log = run_simulation(
        model_path=model_path,
        robot=robot,
        mpc=mpc,
        control_mode=control_mode,
        physics_period=physics_period,
        low_level_period=low_level_period,
        mpc_period=mpc_period,
        mpc_loops=mpc_loops,
        kp=kp,
        kd=kd,
        delay_mode=delay_mode,
        viewer_enabled=viewer,
        disturbance=disturbance,
        disturbance_time=disturbance_time,
        kick_velocity=kick_velocity,
        force_y=force_y,
        force_duration=force_duration,
        log_period=log_period,
    )

    if plot:
        joint_names = [str(name) for name in robot.model.names[2:]]
        plot_simulation(log, joint_names)


if __name__ == "__main__":
    main()
