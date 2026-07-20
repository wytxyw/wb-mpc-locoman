import numpy as np
import casadi as ca
import pinocchio as pin
from scipy.interpolate import interp1d

from dynamics import DynamicsWholeBodyTorque
from .ocp import OCP


class OCPWholeBodyRNEA(OCP):
    def __init__(self, robot, nodes, tau_nodes, warm_start, include_acc=True):
        super().__init__(robot, nodes, tau_nodes, warm_start)

        self.dyn = DynamicsWholeBodyTorque(self.model, self.mass, self.ee_frames)

        # Nominal State
        self.x_nom = np.concatenate((self.robot.q0, [0] * self.nv))  # joint pos + vel

        # Store solutions
        self.tau_sol = []

        # Whether to include accelerations in the input (necessary for Fatrop solver)
        self.include_acc = include_acc
        if self.include_acc:
            self.na_opt = self.nv
        else:
            self.na_opt = 0

        self.warm_start_mode = "original"
        self.warm_start_context = None
        self.warm_base_residuals = []

    def set_weights(self):
        # State and input weights
        Q_base_pos_diag = np.concatenate((
            [0] * 2,      # base x/y
            [1000],       # base z
            [10000] * 2,  # base rot x/y
            [0],          # base rot z
        ))
        Q_joint_pos_diag = np.tile([1000, 500, 500], 4)  # hip, thigh, calf
        Q_joint_pos_diag = np.concatenate((Q_joint_pos_diag, [100] * self.arm_joints))  # arm

        Q_vel_diag = np.concatenate((
            [2000] * 2,  # base lin x/y
            [1000],      # base lin z
            [1000] * 2,  # base ang x/y
            [2000],      # base ang z
            [2] * 12,    # joint vel (legs)
            [10] * self.arm_joints  # joint vel (arm)
        ))

        Q_diag = np.concatenate((Q_base_pos_diag, Q_joint_pos_diag, Q_vel_diag))
        R_diag = np.concatenate((
            [1e-3] * self.na_opt,     # accelerations
            [5e-4] * self.nf,         # forces
            [1e-4] * 12,              # leg joint torques
            [1e-2] * self.arm_joints  # arm joint torques
        ))

        self.opti.set_value(self.Q_diag, Q_diag)
        self.opti.set_value(self.R_diag, R_diag)

    def setup_variables(self):
        # State size
        self.nx = self.nq + self.nv  # positions + velocities
        self.ndx_opt = self.nv * 2  # position deltas + velocities

        # Input size: Adaptive for each node
        self.nu_opt = (
            [self.na_opt + self.nf + self.nj] * self.tau_nodes +  # accelerations + forces + torques
            [self.na_opt + self.nf] * (self.nodes - self.tau_nodes)  # accelerations + forces
        )
        self.f_idx = self.na_opt  # start index for forces
        self.tau_idx = self.f_idx + self.nf  # start index for torques

        # Decision variables
        self.DX_opt = []
        self.U_opt = []
        for i in range(self.nodes):
            self.DX_opt.append(self.opti.variable(self.ndx_opt))
            self.U_opt.append(self.opti.variable(self.nu_opt[i]))
        self.DX_opt.append(self.opti.variable(self.ndx_opt))

    def setup_targets(self):
        # Desired state
        x_des = ca.vertcat(self.robot.q0, self.base_vel_des, [0] * self.nj)  # Nominal q + base target + zero joint vel
        self.dx_des = self.dyn.state_difference()(self.x_init, x_des)

        # Desired forces, using front/rear weight distribution
        front_ratio = self.robot.front_force_ratio
        rear_ratio = 1.0 - front_ratio
        front_scaling = front_ratio * 2  # ensure avg scaling is 1.0
        rear_scaling = rear_ratio * 2    # ensure avg scaling is 1.0
        f_gravity = 9.81 * self.mass
        f_front = ca.repmat(ca.vertcat(0, 0, front_scaling * f_gravity / self.n_contacts), 2, 1)
        f_rear = ca.repmat(ca.vertcat(0, 0, rear_scaling * f_gravity / self.n_contacts), 2, 1)
        self.f_des = ca.vertcat(f_front, f_rear)
        if self.arm_ee_frame:
            self.f_des = ca.vertcat(self.f_des, [0] * 3)  # zero force at end-effector

        # Desired input: Use this for warm starting
        self.u_des = ca.vertcat([0] * self.na_opt, self.f_des, [0] * self.nj)  # zero acc + torque

    def setup_objective(self):
        obj = 0
        Q = ca.diag(self.Q_diag)
        R = ca.diag(self.R_diag)
        for i in range(self.nodes):
            # Track desired state and input
            dx = self.DX_opt[i]
            u = self.U_opt[i]
            if i >= self.tau_nodes:
                # Torques are removed from the input at this point
                u = ca.vertcat(u, [0] * self.nj)  # pad with zeros

            err_dx = dx - self.dx_des
            err_u = u - self.u_des
            obj += err_dx.T @ Q @ err_dx
            obj += err_u.T @ R @ err_u

        # Final state
        dx = self.DX_opt[self.nodes]
        err_dx = dx - self.dx_des
        obj += err_dx.T @ Q @ err_dx

        return obj

    def setup_dynamics_constraints(self, i):
        # Gather all state and input info
        dx = self.DX_opt[i]
        dq = dx[:self.nv]  # delta q, not v
        dv = dx[self.nv:]  # delta v
        q = self.get_q(i)
        v = self.get_v(i)
        a = self.get_a(i)
        forces = self.get_forces(i)
        tau_j = self.get_tau(i)
        dt = self.dts[i]

        # Dynamics constraint
        dx_next = self.DX_opt[i+1]
        dq_next = dx_next[:self.nv]
        dv_next = dx_next[self.nv:]
        # self.opti.subject_to(dq_next == dq + v * dt + 0.5 * a * dt**2)
        start = self.opti.g.numel()
        self.opti.subject_to(dq_next == dq + v * dt)
        if self.include_acc:
            # Otherwise a inherently uses this finite difference
            self.opti.subject_to(dv_next == dv + a * dt)
        self.record_constraint_group("state integration", start)

        # RNEA constraint
        tau_rnea = self.dyn.rnea_dynamics()(q, v, a, forces)
        start = self.opti.g.numel()
        self.opti.subject_to(tau_rnea[:6] == [0] * 6)  # base
        self.record_constraint_group("RNEA base equality", start)

        # Torque constraints
        if i < self.tau_nodes:
            start = self.opti.g.numel()
            self.opti.subject_to(tau_rnea[6:] == tau_j)  # joints
            self.record_constraint_group("RNEA joint equality", start)

            # Torque limits
            tau_min = -self.robot.joint_torque_max
            tau_max = self.robot.joint_torque_max
            start = self.opti.g.numel()
            self.opti.subject_to(self.opti.bounded(tau_min, tau_j, tau_max))
            self.record_constraint_group("torque bounds", start)

    def get_q(self, i):
        dx = self.DX_opt[i]
        x = self.dyn.state_integrate()(self.x_init, dx)
        return x[:self.nq]

    def get_v(self, i):
        dx = self.DX_opt[i]
        x = self.dyn.state_integrate()(self.x_init, dx)
        return x[self.nq:]

    def get_a(self, i):
        if self.include_acc:
            a = self.U_opt[i][:self.na_opt]
        else:
            # Finite difference
            v = self.get_v(i)
            v_next = self.get_v(i + 1)
            a = (v_next - v) / self.dts[i]
        return a

    def get_forces(self, i):
        return self.U_opt[i][self.f_idx:self.tau_idx]

    def get_tau(self, i):
        return self.U_opt[i][self.tau_idx:]

    def get_tau_sol(self, i):
        u_sol = self.U_prev[i]
        tau_sol = u_sol[self.tau_idx:]
        return tau_sol

    def warm_start_variables(self):
        if self.warm_start_mode == "contact_aware" and self.warm_start_context is not None:
            self._warm_start_contact_aware()
            return

        # Previous solution for dx
        if self.DX_prev is not None:
            for i in range(self.nodes + 1):
                dx_prev = self.DX_prev[i]
                self.opti.set_initial(self.DX_opt[i], dx_prev)
                continue

        # Previous solution for acc, tau
        # Tracking target for f (gravity compensation)
        if self.U_prev is not None:
            contact_schedule = self.opti.value(self.contact_schedule)
            for i in range(self.nodes):
                f_des = self.opti.value(self.f_des)
                for j in range(self.n_feet):
                    # Set forces to zero if not in contact
                    if contact_schedule[j, i] == 0:
                        f_des[3 * j : 3 * j + 3] = [0] * 3
                if self.arm_ee_frame:
                    f_des[3*self.n_feet:] = self.opti.value(self.arm_force_des)

                u_prev = self.U_prev[i]
                a_prev = u_prev[:self.na_opt]
                u_warm = ca.vertcat(a_prev, f_des)
                if i < self.tau_nodes:
                    tau_prev = u_prev[self.tau_idx:]
                    u_warm = ca.vertcat(u_warm, tau_prev)
                self.opti.set_initial(self.U_opt[i], u_warm)

        if self.lam_g is not None:
            self.opti.set_initial(self.opti.lam_g, self.lam_g)

    def store_warm_start_context(self, x_init, t_current):
        """Store metadata only after the caller accepts and retracts a solution."""
        dts = np.array([self.opti.value(dt) for dt in self.dts], dtype=float)
        absolute_states = []
        for dx in self.DX_prev:
            x = self.dyn.state_integrate()(x_init, dx)
            absolute_states.append(np.array(x).reshape(-1))
        self.warm_start_context = {
            "x_init": np.array(x_init).reshape(-1).copy(),
            "time": float(t_current),
            "times": np.concatenate(([0.0], np.cumsum(dts))),
            "states": absolute_states,
            "inputs": [np.array(u).reshape(-1).copy() for u in self.U_prev],
            "contacts": np.array(self.opti.value(self.contact_schedule)).copy(),
        }

    def _warm_start_contact_aware(self):
        context = self.warm_start_context
        shift = max(float(self.t_current) - context["time"], 0.0)
        dts = np.array([self.opti.value(dt) for dt in self.dts], dtype=float)
        query_times = shift + np.concatenate(([0.0], np.cumsum(dts)))
        previous_times = context["times"]
        current_contacts = np.array(self.opti.value(self.contact_schedule))
        x_init = np.array(self.opti.value(self.x_init)).reshape(-1)
        warm_states = []

        for i, query in enumerate(query_times):
            lo, hi, alpha = self._interpolation_indices(previous_times, query)
            x_lo = context["states"][lo]
            x_hi = context["states"][hi]
            q = pin.interpolate(self.model, x_lo[:self.nq], x_hi[:self.nq], alpha)
            v = (1 - alpha) * x_lo[self.nq:] + alpha * x_hi[self.nq:]
            x = np.concatenate((q, v))
            dx = np.array(self.dyn.state_difference()(x_init, x)).reshape(-1)
            if i == 0:
                dx[:] = 0
                x = x_init
            warm_states.append(x)
            self.opti.set_initial(self.DX_opt[i], dx)

        self.warm_base_residuals = []
        input_times = previous_times[:-1]
        for i, query in enumerate(query_times[:-1]):
            lo, hi, alpha = self._interpolation_indices(input_times, query)
            u_lo = context["inputs"][lo]
            u_hi = context["inputs"][hi]
            a = (1 - alpha) * u_lo[:self.na_opt] + alpha * u_hi[:self.na_opt]
            old_forces = (
                (1 - alpha) * u_lo[self.f_idx:self.tau_idx]
                + alpha * u_hi[self.f_idx:self.tau_idx]
            )
            forces = np.array(self.opti.value(self.f_des)).reshape(-1)
            old_contact = context["contacts"][:, lo if alpha < 0.5 else hi]

            for foot in range(self.n_feet):
                sl = slice(3 * foot, 3 * foot + 3)
                if current_contacts[foot, i] == 0:
                    forces[sl] = 0
                elif old_contact[foot] == 1:
                    forces[sl] = self._project_friction_force(old_forces[sl])
            if self.arm_ee_frame:
                forces[3*self.n_feet:] = np.array(
                    self.opti.value(self.arm_force_des)
                ).reshape(-1)

            q = warm_states[i][:self.nq]
            v = warm_states[i][self.nq:]
            tau_rnea = np.array(self.dyn.rnea_dynamics()(q, v, a, forces)).reshape(-1)
            mass_matrix = pin.crba(self.model, self.data, q)
            a[:6] += np.linalg.solve(mass_matrix[:6, :6], -tau_rnea[:6])
            tau_rnea = np.array(self.dyn.rnea_dynamics()(q, v, a, forces)).reshape(-1)
            self.warm_base_residuals.append(np.linalg.norm(tau_rnea[:6], ord=np.inf))
            u_warm = np.concatenate((a, forces))
            if i < self.tau_nodes:
                tau = np.clip(
                    tau_rnea[6:],
                    -self.robot.joint_torque_max,
                    self.robot.joint_torque_max,
                )
                u_warm = np.concatenate((u_warm, tau))
            u_warm = self._append_suf_warm_start(
                i, u_warm, context, lo if alpha < 0.5 else hi,
                current_contacts[:, i], old_contact, q,
            )
            self.opti.set_initial(self.U_opt[i], u_warm)

        # Multipliers correspond to the previous contact mode and are intentionally cleared.
        self.lam_g = None

    @staticmethod
    def _interpolation_indices(times, query):
        query = np.clip(query, times[0], times[-1])
        hi = min(np.searchsorted(times, query, side="right"), len(times) - 1)
        lo = max(hi - 1, 0)
        if hi == lo or times[hi] == times[lo]:
            return lo, hi, 0.0
        return lo, hi, float((query - times[lo]) / (times[hi] - times[lo]))

    def _project_friction_force(self, force):
        force = np.asarray(force, dtype=float).copy()
        force[2] = max(force[2], 1e-3)
        tangential = force[:2]
        scale = self.friction_mu * np.cos(np.pi / self.friction_sides)
        ratios = [1.0]
        for j in range(self.friction_sides):
            direction = np.array([
                np.cos(2 * np.pi * j / self.friction_sides),
                np.sin(2 * np.pi * j / self.friction_sides),
            ])
            projected = direction @ tangential
            if projected > 0:
                ratios.append(0.95 * scale * force[2] / projected)
        force[:2] *= min(ratios)
        return force

    def _append_suf_warm_start(self, i, u_warm, context, source,
                               current_contacts, old_contacts, q):
        return u_warm

    def warm_start_interpolate(self):
        """
        Testing function to evaluate warm-starting with time-interpolation of the previous solution.
        """
        dts = [self.opti.value(self.dts[i]) for i in range(self.nodes)]
        t_prev = np.concatenate(([0], np.cumsum(dts)))
        t_new = t_prev + dts[0]  # shifted by the first timestep

        # Interpolate previous solution
        if self.DX_prev is not None:
            DX_prev_array = np.array(self.DX_prev)
            DX_interp_fn = interp1d(t_prev, DX_prev_array, axis=0, kind='linear', fill_value='extrapolate')
            DX_init = self.DX_prev[1]
            for i in range(self.nodes + 1):
                DX_interp = DX_interp_fn(t_new[i])
                DX_warm = DX_interp - DX_init  # always with respect to the initial state
                self.opti.set_initial(self.DX_opt[i], DX_warm)

        # Interpolate previous solution for acc, tau
        # Tracking target for f (gravity compensation)
        if self.U_prev is not None:
            t_prev_tau = t_prev[:self.tau_nodes]
            t_prev_no_tau = t_prev[self.tau_nodes:self.nodes]
            U_prev_tau = np.array(self.U_prev[:self.tau_nodes])
            U_prev_no_tau = np.array(self.U_prev[self.tau_nodes:])
            U_interp_tau_fn = interp1d(t_prev_tau, U_prev_tau, axis=0, kind='linear', fill_value='extrapolate')
            U_interp_no_tau_fn = interp1d(t_prev_no_tau, U_prev_no_tau, axis=0, kind='linear', fill_value='extrapolate')

            contact_schedule = self.opti.value(self.contact_schedule)
            for i in range(self.nodes):
                f_des = self.opti.value(self.f_des)
                for j in range(self.n_feet):
                    # Set forces to zero if not in contact
                    if contact_schedule[j, i] == 0:
                        f_des[3 * j : 3 * j + 3] = [0] * 3

                if i < self.tau_nodes:
                    U_interp = U_interp_tau_fn(t_new[i])
                    a = U_interp[:self.na_opt]
                    tau = U_interp[self.tau_idx:]
                    U_warm = ca.vertcat(a, f_des, tau)
                else:
                    U_interp = U_interp_no_tau_fn(t_new[i])
                    a = U_interp[:self.na_opt]
                    U_warm = ca.vertcat(a, f_des)
                self.opti.set_initial(self.U_opt[i], U_warm)

        if self.lam_g is not None:
            self.opti.set_initial(self.opti.lam_g, self.lam_g)

    def retract_opti_sol(self, retract_all=True):
        # Retract self.opti solution stored in self.sol
        self.DX_prev = [self.sol.value(dx) for dx in self.DX_opt]
        self.U_prev = [self.sol.value(u) for u in self.U_opt]
        self.lam_g = self.sol.value(self.opti.lam_g)
        x_init = self.opti.value(self.x_init)

        for dx_sol, u_sol in zip(self.DX_prev, self.U_prev):
            x_sol = self.dyn.state_integrate()(x_init, dx_sol)
            self.q_sol.append(np.array(x_sol[:self.nq]))
            self.v_sol.append(np.array(x_sol[self.nq:]))
            self.a_sol.append(np.array(u_sol[:self.na_opt]))
            self.forces_sol.append(np.array(u_sol[self.f_idx:self.tau_idx]))
            self.tau_sol.append(np.array(u_sol[self.tau_idx:]))

            if not retract_all:
                return

        x_last = self.dyn.state_integrate()(x_init, self.DX_prev[-1])
        self.q_sol.append(np.array(x_last[:self.nq]))
        self.v_sol.append(np.array(x_last[self.nq:]))

    def retract_stacked_sol(self, sol_x, retract_all=True):
        # Retract the given solution, which contains all stacked states and inputs
        self.DX_prev = []
        self.U_prev = []
        x_init = self.opti.value(self.x_init)
        idx = 0

        for i in range(self.nodes):
            nx_opt = self.ndx_opt + self.nu_opt[i]
            sol = sol_x[idx : idx + nx_opt]
            idx += nx_opt

            dx_sol = sol[:self.ndx_opt]
            u_sol = sol[self.ndx_opt:]
            x_sol = self.dyn.state_integrate()(x_init, dx_sol)
            self.DX_prev.append(np.array(dx_sol))
            self.U_prev.append(np.array(u_sol))
            
            if i == 0 or retract_all:
                self.q_sol.append(np.array(x_sol[:self.nq]))
                self.v_sol.append(np.array(x_sol[self.nq:]))
                self.a_sol.append(np.array(u_sol[:self.na_opt]))
                self.forces_sol.append(np.array(u_sol[self.f_idx:self.tau_idx]))
                self.tau_sol.append(np.array(u_sol[self.tau_idx:]))

        dx_last = sol_x[-self.ndx_opt:]
        x_last = self.dyn.state_integrate()(x_init, dx_last)
        self.DX_prev.append(np.array(dx_last))

        if retract_all:
            self.q_sol.append(np.array(x_last[:self.nq]))
            self.v_sol.append(np.array(x_last[self.nq:]))

    def compile_solution(self, num_steps=3):
        # Compile the first num_steps of the solution, to easily load on hardware
        nx_opt = self.ndx_opt + self.nu_opt[0]  # num_steps should be <= tau_nodes
        sol_x = ca.MX.sym("sol_x", num_steps * nx_opt)
        x_init = ca.MX.sym("x_init", self.nx)

        q_sol, v_sol, a_sol, forces_sol, tau_sol = [], [], [], [], []
        idx = 0

        for i in range(num_steps):
            sol = sol_x[idx : idx + nx_opt]
            idx += nx_opt

            dx_sol = sol[:self.ndx_opt]
            u_sol = sol[self.ndx_opt:]
            x_sol = self.dyn.state_integrate()(x_init, dx_sol)

            q_sol.append(x_sol[:self.nq])
            v_sol.append(x_sol[self.nq:])
            a_sol.append(u_sol[:self.na_opt])
            forces_sol.append(u_sol[self.f_idx:self.tau_idx])
            tau_sol.append(u_sol[self.tau_idx:])

        # Stack lists into outputs
        q_out = ca.horzcat(*q_sol).T
        v_out = ca.horzcat(*v_sol).T
        a_out = ca.horzcat(*a_sol).T
        forces_out = ca.horzcat(*forces_sol).T
        tau_out = ca.horzcat(*tau_sol).T

        # Create function
        retract_function = ca.Function(
            "retract_solution",
            [sol_x, x_init],
            [q_out, v_out, a_out, forces_out, tau_out],
            ["sol_x", "x_init"],
            ["q", "v", "a", "forces", "tau"]
        )

        # Generate C code
        retract_function.generate("retract_solution.c")
