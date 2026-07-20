import time

import casadi as ca
import numpy as np
import pinocchio as pin

from args import *
from optimization import make_ocp
from utils.robot import *


# Robot and tracking targets
reference_pose = "standing_with_arm_up"
arm_joints = 4
base_vel_des = np.array([0.1, 0, 0, 0, 0, 0])
arm_vel_des = np.array([0.1, 0, -0.2])
arm_force_des = np.array([0, 0, 0])

# OCP
nodes = 14
tau_nodes = 3
dt_min = 0.015
dt_max = 0.08
suf_nodes = 2
suf_weight = 1.0
suf_min = 0.0
suf_slack_weight = 1e4
suf_torque_margin = 0.0
suf_friction_margin = 0.0
suf_radius_scale = 100.0

# Contact and gait
friction_model = "pyramid"
friction_mu = 0.9
friction_sides = 4
gait_type = "walk"  # "stand", "walk" or "trot"
gait_period = 0.8
swing_height = 0.07
swing_vel_limits = [0.1, -0.2]

# Solver and experiment
solver = "fatrop"
warm_start_mode = "contact_aware"  # "off", "original" or "contact_aware"
suf_response_bound = "box_inner"  # "soc_squared" or "box_inner"
compile_solver = False
load_compiled_solver = None
solver_max_iter = 50
solver_tol = 1e-6
mpc_loops = 20
warmup_loops = 0
deadline_ms = 12.5
feasibility_tol = 1e-5
rho_tol = 1e-7

# Diagnostics
compare_baseline = True
debug_suf = False
slow_solve_ms = 150.0


def make_robot():
    robot = B2_Z1(reference_pose=reference_pose, arm_joints=arm_joints)
    robot.set_gait_sequence(gait_type, gait_period)
    pin.computeAllTerms(robot.model, robot.data, robot.q0, np.zeros(robot.model.nv))
    return robot


def make_problem(dynamics):
    dyn_args = DYN_ARGS[dynamics].copy()
    if dynamics == "whole_body_rnea_suf":
        dyn_args.update({
            "suf_nodes": suf_nodes,
            "suf_weight": suf_weight,
            "suf_min": suf_min,
            "suf_slack_weight": suf_slack_weight,
            "suf_torque_margin": suf_torque_margin,
            "suf_friction_margin": suf_friction_margin,
            "suf_response_bound": suf_response_bound,
            "suf_radius_scale": suf_radius_scale,
        })

    ocp = make_ocp(
        dynamics=dynamics,
        dyn_args=dyn_args,
        robot=make_robot(),
        nodes=nodes,
        tau_nodes=tau_nodes,
        warm_start=warm_start_mode != "off",
        friction_model=friction_model,
        friction_mu=friction_mu,
        friction_sides=friction_sides,
    )
    ocp.warm_start_mode = warm_start_mode
    ocp.set_time_params(dt_min, dt_max)
    ocp.set_swing_params(swing_height, swing_vel_limits)
    ocp.set_tracking_targets(base_vel_des, arm_vel_des, arm_force_des)
    return ocp


def solver_options():
    options = {"opts": SOLVER_ARGS[solver]["opts"].copy()}
    options["opts"]["print_time"] = False
    options["opts"]["fatrop.max_iter"] = solver_max_iter
    options["opts"]["fatrop.tol"] = solver_tol
    return options


def max_nominal_margins(ocp, node):
    forces = np.array(ocp.U_prev[node][ocp.f_idx:ocp.tau_idx]).reshape(-1)
    friction_margin = np.inf
    rows = [np.array(row).reshape(3) for row in ocp.friction_pyramid_rows()]
    contacts = np.array(ocp.opti.value(ocp.contact_schedule))[:, node]
    for foot in range(ocp.n_feet):
        if contacts[foot]:
            force = forces[3*foot:3*foot+3]
            friction_margin = min(friction_margin, *[-row @ force for row in rows])
    if node < ocp.tau_nodes:
        tau = np.array(ocp.get_tau_sol(node)).reshape(-1)
    else:
        q = np.array(ocp.q_sol[-1]).reshape(-1)
        v = np.array(ocp.v_sol[-1]).reshape(-1)
        a = np.array(ocp.a_sol[-1]).reshape(-1)
        tau = np.array(ocp.dyn.rnea_dynamics()(q, v, a, forces))[6:].reshape(-1)
    torque_margin = np.min(ocp.robot.joint_torque_max - np.abs(tau))
    return torque_margin, friction_margin


def print_constraint_groups(groups):
    print("Constraint groups (max violation):")
    for name, value in sorted(groups.items(), key=lambda item: -item[1]):
        if value > 1e-12:
            print(" ", name, ":", value)


def print_suf_diagnostics(ocp, radii):
    contacts = np.array(ocp.opti.value(ocp.contact_schedule))
    print("SUF contact order:", ocp.gait_sequence.feet)
    for i, rho in enumerate(radii):
        q = np.array(ocp.dyn.state_integrate()(
            ocp.opti.value(ocp.x_init), ocp.DX_prev[i]
        ))[:ocp.nq].reshape(-1)
        singular_values, rank, residual = ocp.support_range_diagnostic(q, contacts[:, i])
        u_suf = np.array(ocp.U_prev[i][ocp.suf_idx[i]:]).reshape(-1)
        K_value = u_suf[1:1+ocp.nk_suf].reshape((3*ocp.n_feet, 3), order="F")
        mask = np.repeat(contacts[:, i], 3)
        J_s = np.array(ocp.support_jacobian(q))
        J_d = np.array(ocp.disturbance_jacobian(q))
        base_residual = np.linalg.norm(
            J_s.T[:6, :] @ (mask[:, None] * K_value) + J_d.T[:6, :] * rho,
            ord=np.inf,
        )
        torque_margin, friction_margin = max_nominal_margins(ocp, i)
        print(
            " node", i, "contacts=", "".join(str(int(x)) for x in contacts[:, i]),
            "rank=", rank, "singular_values=", np.array2string(singular_values, precision=3),
            "range_residual=", residual, "rho=", rho,
            "base_residual=", base_residual, "torque_margin=", torque_margin,
            "friction_margin=", friction_margin,
        )


def mpc_loop(ocp):
    results = {
        "solve_times": [], "initial_cv": [], "final_cv": [], "accepted": [],
        "solver_returned": [], "suf": [], "switch_times": [], "nonswitch_times": [],
        "group_max": {}, "iterations": [], "evaluations": [],
    }
    failures = 0
    x_init = ocp.x_nom.copy()
    previous_contacts = None
    ocp.update_params(x_init, 0)
    ocp.init_solver(solver, solver_options())
    if debug_suf and hasattr(ocp, "print_layout"):
        ocp.print_layout()
    if compile_solver:
        ocp.compile_solver()

    if load_compiled_solver:
        solver_function = ca.external("solver_function", "codegen/lib/" + load_compiled_solver)
    else:
        solver_function = ocp.solver_function

    for k in range(warmup_loops + mpc_loops):
        t_current = k * dt_min
        ocp.update_params(x_init, t_current)
        params = ocp.get_solver_params()
        stacked_params = ocp.opti.value(ocp.opti.p)
        initial_x = ocp.opti.value(ocp.opti.x, ocp.opti.initial())
        g, lbg, ubg = ocp.g_data(initial_x, stacked_params)
        initial_cv = float(ocp.constr_viol_norm_inf(g, lbg, ubg))
        contacts = np.array(ocp.opti.value(ocp.contact_schedule))
        contact_nodes = getattr(ocp, "suf_nodes", 1)
        switched = previous_contacts is not None and np.any(
            contacts[:, :contact_nodes] != previous_contacts[:, :contact_nodes]
        )

        solver_returned = True
        start = time.perf_counter()
        try:
            sol_x = solver_function(*params)
        except RuntimeError as error:
            print("Solver failed:", error)
            solver_returned = False
            sol_x = initial_x
        solve_time = time.perf_counter() - start

        g, lbg, ubg = ocp.g_data(sol_x, stacked_params)
        cv = float(ocp.constr_viol_norm_inf(g, lbg, ubg))
        groups = ocp.constraint_violation_groups(sol_x, stacked_params)
        stats = solver_function.stats()
        success = stats.get("success", True) if not load_compiled_solver else True
        radii = ocp.get_suf_values_from_stacked(sol_x) if hasattr(
            ocp, "get_suf_values_from_stacked"
        ) else np.array([])
        finite = np.all(np.isfinite(np.array(sol_x))) and np.isfinite(cv)
        accepted = (
            solver_returned and success and finite and cv < feasibility_tol
            and np.all(radii >= -rho_tol)
        )

        if accepted:
            ocp.retract_stacked_sol(sol_x, retract_all=False)
            ocp.store_warm_start_context(x_init, t_current)
            dx_sol = ocp.DX_prev[1]
            x_init = np.array(ocp.dyn.state_integrate()(x_init, dx_sol)).reshape(-1)
            previous_contacts = contacts.copy()
            radii = np.maximum(radii, 0)
            if k >= warmup_loops:
                results["suf"].extend(radii.tolist())
            if debug_suf and radii.size:
                print_suf_diagnostics(ocp, radii)
        else:
            failures += 1
            ocp.lam_g = None

        detailed = debug_suf or not accepted or switched or solve_time * 1000 > slow_solve_ms
        if detailed:
            print("loop=", k, "time=", t_current, "solve_ms=", solve_time * 1000,
                  "initial_cv=", initial_cv, "final_cv=", cv, "accepted=", accepted)
            print_constraint_groups(groups)
            if ocp.warm_base_residuals:
                print("Warm-start base RNEA residuals:", np.max(ocp.warm_base_residuals))

        if k >= warmup_loops:
            results["solve_times"].append(solve_time)
            results["initial_cv"].append(initial_cv)
            results["final_cv"].append(cv)
            results["accepted"].append(accepted)
            results["solver_returned"].append(solver_returned)
            target = "switch_times" if switched else "nonswitch_times"
            results[target].append(solve_time)
            iterations = stats.get("fatrop", {}).get("iterations_count", stats.get("iter_count", np.nan))
            results["iterations"].append(iterations)
            evaluations = stats.get("fatrop", {}).get("eval_cv_count", stats.get("n_call_nlp_g", np.nan))
            results["evaluations"].append(evaluations)
            for name, value in groups.items():
                results["group_max"][name] = max(results["group_max"].get(name, 0), value)

    print("Rejected candidates:", failures)
    return results


def print_stats(name, results):
    times = np.array(results["solve_times"]) * 1000
    print("**************", name, "**************")
    print("Mean/median solve time (ms):", np.mean(times), np.median(times))
    print("Std/p95/p99/max solve time (ms):", np.std(times), np.percentile(times, 95),
          np.percentile(times, 99), np.max(times))
    print("Deadline-miss ratio:", np.mean(times > deadline_ms))
    print("Solver-return ratio:", np.mean(results["solver_returned"]))
    print("Accepted-feasible ratio:", np.mean(results["accepted"]))
    print("Mean initial/final CV:", np.mean(results["initial_cv"]), np.mean(results["final_cv"]))
    for label in ("switch_times", "nonswitch_times"):
        values = np.array(results[label]) * 1000
        if values.size:
            print(label, "mean/max (ms):", np.mean(values), np.max(values))
    if results["suf"]:
        print("Accepted SUF mean/min/max (N):", np.mean(results["suf"]),
              np.min(results["suf"]), np.max(results["suf"]))
    print("Mean solver iterations:", np.nanmean(results["iterations"]))
    print("Mean constraint evaluations:", np.nanmean(results["evaluations"]))
    print_constraint_groups(results["group_max"])


def run(dynamics):
    ocp = make_problem(dynamics)
    results = mpc_loop(ocp)
    print_stats(dynamics, results)
    return results


def main():
    print("Gait:", gait_type, "warm start:", warm_start_mode,
          "SUF response bound:", suf_response_bound)
    print("SUF scaling: radius", suf_radius_scale, "N; contact response", 9.81 * make_robot().data.mass[0], "N")
    baseline = run("whole_body_rnea") if compare_baseline else None
    robust = run("whole_body_rnea_suf")
    if baseline:
        baseline_time = np.average(baseline["solve_times"])
        robust_time = np.average(robust["solve_times"])
        print("Relative solve-time overhead:", robust_time / baseline_time - 1)


if __name__ == "__main__":
    main()
