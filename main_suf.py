import time

import numpy as np
import pinocchio as pin
import casadi as ca

from args import *
from utils.robot import *
from optimization import make_ocp


# Robot params
robot_name = "b2_z1"
reference_pose = "standing_with_arm_up"
arm_joints = 4

# Tracking targets
base_vel_des = np.array([0.1, 0, 0, 0, 0, 0]) # linear + angular velocity
arm_vel_des = np.array([0.1, 0, -0.2]) # arm EE velocity (relative to the base)
arm_force_des = np.array([0, 0, 0]) # arm EE force (global)

# OCP params
nodes = 14 # OCP nodes
tau_nodes = 3 # add torque limits for this many nodes
dt_min = 0.015 # initial time step
dt_max = 0.08 # final time step

# SUF params
suf_nodes = 2 # optimize SUF on the first nodes
suf_weight = 1.0
suf_min = 0.0 # soft minimum SUF [N]
suf_slack_weight = 1e4
suf_torque_margin = 0.0 # Nm
suf_friction_margin = 0.0 # N

# Shared nominal/SUF contact model
friction_model = "pyramid" # "coulomb" or "pyramid" (SUF requires pyramid)
friction_mu = 0.9
friction_sides = 4

# Gait params
gait_type = "walk" # "trot", "walk" or "stand"
gait_period = 0.8 # seconds
swing_height = 0.07 # meters
swing_vel_limits = [0.1, -0.2] # meters/second

# Solver
solver = "fatrop"
warm_start = True
compile_solver = False
load_compiled_solver = None # None or <filename> in "codegen/lib/"

# MPC benchmark
mpc_loops = 200
warmup_loops = 0
deadline_ms = 12.5
compare_baseline = False
print_each_solve = False
debug_suf = True # print raw per-node SUF values on every MPC iteration


def make_robot():
    robot = B2_Z1(reference_pose=reference_pose, arm_joints=arm_joints)
    robot.set_gait_sequence(gait_type, gait_period)
    pin.computeAllTerms(robot.model, robot.data, robot.q0, np.zeros(robot.model.nv))
    return robot


def make_problem(dynamics):
    robot = make_robot()
    dyn_args = DYN_ARGS[dynamics].copy()

    if dynamics == "whole_body_rnea_suf":
        dyn_args.update({
            "suf_nodes": suf_nodes,
            "suf_weight": suf_weight,
            "suf_min": suf_min,
            "suf_slack_weight": suf_slack_weight,
            "suf_torque_margin": suf_torque_margin,
            "suf_friction_margin": suf_friction_margin,
        })

    ocp = make_ocp(
        dynamics=dynamics,
        dyn_args=dyn_args,
        robot=robot,
        nodes=nodes,
        tau_nodes=tau_nodes,
        warm_start=warm_start,
        friction_model=friction_model,
        friction_mu=friction_mu,
        friction_sides=friction_sides,
    )
    ocp.set_time_params(dt_min, dt_max)
    ocp.set_swing_params(swing_height, swing_vel_limits)
    ocp.set_tracking_targets(base_vel_des, arm_vel_des, arm_force_des)
    return ocp


def print_suf_debug(ocp, k, t_current, sol_x, cv):
    if not hasattr(ocp, "get_suf_values_from_stacked"):
        return

    if k == 0:
        print("SUF debug contact order: ", ocp.gait_sequence.feet)

    suf = ocp.get_suf_values_from_stacked(sol_x)
    contact_schedule = np.array(ocp.opti.value(ocp.contact_schedule))
    contacts = [
        "".join(str(int(value)) for value in contact_schedule[:, i])
        for i in range(ocp.suf_nodes)
    ]
    negative_nodes = np.flatnonzero(suf < 0).tolist()
    print(
        "SUF debug: loop=", k,
        " time=", t_current,
        " raw_rho=", np.array2string(suf, precision=10),
        " contacts=", contacts,
        " negative_nodes=", negative_nodes,
        " CV=", cv,
    )


def mpc_loop(ocp):
    solve_times = []
    constr_viol = []
    suf_values = []

    # Initialize params
    x_init = ocp.x_nom
    t_current = 0
    ocp.update_params(x_init, t_current)

    # Initialize solver
    ocp.init_solver(solver, SOLVER_ARGS[solver])
    if compile_solver:
        ocp.compile_solver()

    if load_compiled_solver:
        solver_function = ca.external(
            "solver_function", "codegen/lib/" + load_compiled_solver
        )
    else:
        solver_function = ocp.solver_function

    for k in range(warmup_loops + mpc_loops):
        # Update params
        t_current = k * dt_min
        ocp.update_params(x_init, t_current)
        solver_params = ocp.get_solver_params()

        # Solve
        start_time = time.perf_counter()
        sol_x = solver_function(*solver_params)
        sol_time = time.perf_counter() - start_time

        # Constraint violation
        stacked_params = ocp.opti.value(ocp.opti.p)
        g, lbg, ubg = ocp.g_data(sol_x, stacked_params)
        cv = ocp.constr_viol_norm_inf(g, lbg, ubg)

        if debug_suf:
            print_suf_debug(ocp, k, t_current, sol_x, cv)

        # Retract solution and update x_init
        ocp.retract_stacked_sol(sol_x, retract_all=False)
        dx_sol = ocp.DX_prev[1]
        x_init = ocp.dyn.state_integrate()(x_init, dx_sol)

        if print_each_solve:
            print("Solve time (ms): ", sol_time * 1000)
            print("CV (inf norm): ", cv)

        if k >= warmup_loops:
            solve_times.append(sol_time)
            constr_viol.append(cv)
            if hasattr(ocp, "suf_sol"):
                suf_values.append(ocp.suf_sol[-1])

    return solve_times, constr_viol, suf_values


def print_stats(name, solve_times, constr_viol, suf_values):
    solve_times = np.array(solve_times) * 1000

    print("**************", name, "**************")
    print("Avg solve time (ms): ", np.average(solve_times))
    print("Std solve time (ms): ", np.std(solve_times))
    print("95th percentile (ms): ", np.percentile(solve_times, 95))
    print("Max solve time (ms): ", np.max(solve_times))
    print("Deadline misses: ", np.mean(solve_times > deadline_ms))
    print("Avg CV (inf norm): ", np.average(constr_viol))

    if suf_values:
        print("Avg SUF (N): ", np.average(suf_values))
        print("Min SUF (N): ", np.min(suf_values))


def run(dynamics):
    ocp = make_problem(dynamics)
    results = mpc_loop(ocp)
    print_stats(dynamics, *results)
    return results


def main():
    baseline = None
    if compare_baseline:
        baseline = run("whole_body_rnea")

    robust = run("whole_body_rnea_suf")

    if baseline:
        baseline_time = np.average(baseline[0])
        robust_time = np.average(robust[0])
        print("Relative solve-time overhead: ", robust_time / baseline_time - 1)


if __name__ == "__main__":
    main()
