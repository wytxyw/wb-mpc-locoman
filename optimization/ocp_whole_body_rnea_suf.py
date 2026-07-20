import numpy as np

import casadi as ca
import pinocchio as pin
import pinocchio.casadi as cpin
from scipy.optimize import linprog

from .ocp_whole_body_rnea import OCPWholeBodyRNEA


class OCPWholeBodyRNEASUF(OCPWholeBodyRNEA):
    def __init__(
        self,
        robot,
        nodes,
        tau_nodes,
        warm_start,
        include_acc=True,
        suf_nodes=2,
        suf_weight=1.0,
        suf_min=0.0,
        suf_slack_weight=1e4,
        suf_torque_margin=0.0,
        suf_friction_margin=0.0,
        suf_response_bound="soc_squared",
        suf_radius_scale=100.0,
    ):
        super().__init__(robot, nodes, tau_nodes, warm_start, include_acc)

        if suf_nodes > tau_nodes:
            raise ValueError("suf_nodes must be smaller than or equal to tau_nodes")

        self.suf_nodes = suf_nodes
        self.suf_weight = suf_weight
        self.suf_min = suf_min
        self.suf_slack_weight = suf_slack_weight
        self.suf_friction_margin = suf_friction_margin
        if suf_response_bound not in ("soc_squared", "box_inner"):
            raise ValueError("suf_response_bound must be 'soc_squared' or 'box_inner'")
        self.suf_response_bound = suf_response_bound
        self.suf_radius_scale = suf_radius_scale

        torque_margin = np.asarray(suf_torque_margin)
        if torque_margin.ndim == 0:
            torque_margin = np.full(self.nj, torque_margin)
        self.suf_torque_margin = torque_margin

        self.support_jacobian = self._make_jacobian_function(
            self.foot_frames, "support_jacobian"
        )
        self.disturbance_jacobian = self._make_jacobian_function(
            [self.arm_ee_frame], "disturbance_jacobian"
        )

        self.suf_sol = []
        self.suf_slack_sol = []

    def _make_jacobian_function(self, frame_ids, name):
        q = ca.SX.sym("q", self.nq)
        data = self.dyn.model.createData()
        jacobians = []

        for frame_id in frame_ids:
            J = cpin.computeFrameJacobian(
                self.dyn.model,
                data,
                q,
                frame_id,
                pin.LOCAL_WORLD_ALIGNED,
            )
            jacobians.append(J[:3, :])

        return ca.Function(name, [q], [ca.vertcat(*jacobians)])

    def setup_variables(self):
        # State size
        self.nx = self.nq + self.nv
        self.ndx_opt = self.nv * 2

        # Input size: Adaptive for each node
        self.nu_rnea = (
            [self.na_opt + self.nf + self.nj] * self.tau_nodes
            + [self.na_opt + self.nf] * (self.nodes - self.tau_nodes)
        )

        # SUF variables: radius + scaled foot-force map + slack
        self.nk_suf = 3 * self.n_feet * 3
        self.nu_suf = 1 + self.nk_suf + 1
        self.nu_opt = [
            nu + self.nu_suf if i < self.suf_nodes else nu
            for i, nu in enumerate(self.nu_rnea)
        ]

        self.f_idx = self.na_opt
        self.tau_idx = self.f_idx + self.nf
        self.suf_idx = self.nu_rnea

        # Decision variables
        self.DX_opt = []
        self.U_opt = []
        for i in range(self.nodes):
            self.DX_opt.append(self.opti.variable(self.ndx_opt))
            self.U_opt.append(self.opti.variable(self.nu_opt[i]))
        self.DX_opt.append(self.opti.variable(self.ndx_opt))

    def setup_targets(self):
        super().setup_targets()
        self.u_des = ca.vertcat(self.u_des, [0] * self.nu_suf)

    def set_weights(self):
        # Same baseline weights as OCPWholeBodyRNEA
        Q_base_pos_diag = np.concatenate((
            [0] * 2, # base x/y
            [1000], # base z
            [10000] * 2, # base rot x/y
            [0], # base rot z
        ))
        Q_joint_pos_diag = np.tile([1000, 500, 500], 4) # hip, thigh, calf
        Q_joint_pos_diag = np.concatenate((Q_joint_pos_diag, [100] * self.arm_joints)) # arm
        Q_vel_diag = np.concatenate((
            [2000] * 2, # base lin x/y
            [1000], # base lin z
            [1000] * 2, # base ang x/y
            [2000], # base ang z
            [2] * 12, # joint vel (legs)
            [10] * self.arm_joints # joint vel (arm)
        ))
        Q_diag = np.concatenate((Q_base_pos_diag, Q_joint_pos_diag, Q_vel_diag))

        R_diag = np.concatenate((
            [1e-3] * self.na_opt, # accelerations
            [5e-4] * self.nf, # forces
            [1e-4] * 12, # leg joint torques
            [1e-2] * self.arm_joints, # arm joint torques
            [0] * self.nu_suf, # SUF variables use a separate objective
        ))

        self.opti.set_value(self.Q_diag, Q_diag)
        self.opti.set_value(self.R_diag, R_diag)

    def setup_objective(self):
        obj = 0

        Q = ca.diag(self.Q_diag)
        R = ca.diag(self.R_diag)

        for i in range(self.nodes):
            # Track desired state and input
            dx = self.DX_opt[i]
            u = self.U_opt[i]

            if i >= self.tau_nodes:
                u = ca.vertcat(u, [0] * self.nj)
            if i >= self.suf_nodes:
                u = ca.vertcat(u, [0] * self.nu_suf)

            err_dx = dx - self.dx_des
            err_u = u - self.u_des

            obj += err_dx.T @ Q @ err_dx
            obj += err_u.T @ R @ err_u

            if i < self.suf_nodes:
                rho, K_lambda, slack = self.get_suf_variables(i)
                obj -= self.suf_weight * rho / self.suf_radius_scale
                obj += self.suf_slack_weight * (slack / self.suf_radius_scale)**2
                obj += 1e-8 * ca.sumsqr(K_lambda / (9.81 * self.mass))

        # Final state
        dx = self.DX_opt[self.nodes]
        err_dx = dx - self.dx_des
        obj += err_dx.T @ Q @ err_dx

        return obj

    def setup_dynamics_constraints(self, i):
        super().setup_dynamics_constraints(i)

        if i < self.suf_nodes:
            self.setup_suf_constraints(i)

    def setup_suf_constraints(self, i):
        q = self.get_q(i)
        forces = self.get_forces(i)
        foot_forces = forces[:3 * self.n_feet]
        tau = self.get_tau(i)
        rho, K_lambda, slack = self.get_suf_variables(i)

        self.opti.set_initial(rho, 0)
        self.opti.set_initial(K_lambda, 0)
        self.opti.set_initial(slack, self.suf_min)

        start = self.opti.g.numel()
        self.opti.subject_to(rho >= 0)
        self.record_constraint_group("rho >= 0", start)
        start = self.opti.g.numel()
        self.opti.subject_to(slack >= 0)
        self.opti.subject_to(rho + slack >= self.suf_min)
        self.record_constraint_group("SUF minimum-radius/slack", start)

        # Mask swing-foot recourse instead of imposing parameter-multiplied
        # equalities. The latter adds 9 structural equalities per foot and can
        # make the NLP overconstrained even when the contact parameter is one.
        contact_mask = ca.vertcat(*[
            ca.repmat(self.contact_schedule[j, i], 3, 1)
            for j in range(self.n_feet)
        ])
        K_active = ca.diag(contact_mask) @ K_lambda

        J_s = self.support_jacobian(q)
        J_d = self.disturbance_jacobian(q)

        # Floating-base balance for every disturbance direction
        start = self.opti.g.numel()
        self.opti.subject_to(J_s.T[:6, :] @ K_active + J_d.T[:6, :] * rho == 0)
        self.record_constraint_group("SUF base equality", start)

        # Joint response after eliminating K_tau
        K_tau = -J_s.T[6:, :] @ K_active - J_d.T[6:, :] * rho
        tau_max = self.robot.joint_torque_max - self.suf_torque_margin

        for j in range(self.nj):
            self._subject_to_ball_row(
                K_tau[j, :], tau_max[j] - tau[j], "SUF torque upper side"
            )
            self._subject_to_ball_row(
                K_tau[j, :], tau_max[j] + tau[j], "SUF torque lower side"
            )

        for j in range(self.n_feet):
            force = foot_forces[3*j:3*j+3]
            K_foot = K_active[3*j:3*j+3, :]
            in_contact = self.contact_schedule[j, i]

            for row in self.friction_pyramid_rows():
                # When the foot is in swing, both nominal force and active
                # recourse are zero. A unit inactive margin keeps the robust
                # inequality strictly inactive instead of creating a
                # zero-gradient 0 <= 0 constraint at every swing node.
                margin = (
                    -row @ force
                    - in_contact * self.suf_friction_margin
                    + (1 - in_contact)
                )
                self._subject_to_ball_row(row @ K_foot, margin, "SUF friction")

    def _subject_to_ball_row(self, response, margin, group):
        start = self.opti.g.numel()
        self.opti.subject_to(margin >= 0)
        if self.suf_response_bound == "soc_squared":
            self.opti.subject_to(ca.sumsqr(response) <= margin**2)
        else:
            bound = margin / np.sqrt(response.numel())
            self.opti.subject_to(self.opti.bounded(-bound, response, bound))
        self.record_constraint_group(group, start)

    def get_tau(self, i):
        if i >= self.tau_nodes:
            return ca.DM.zeros(self.nj)
        return self.U_opt[i][self.tau_idx:self.tau_idx+self.nj]

    def get_suf_variables(self, i):
        return self.get_rho(i), self.get_K_lambda(i), self.get_suf_slack(i)

    def get_rho(self, i):
        u_suf = self.U_opt[i][self.suf_idx[i]:]
        return u_suf[0]

    def get_K_lambda(self, i):
        u_suf = self.U_opt[i][self.suf_idx[i]:]
        return ca.reshape(u_suf[1:1+self.nk_suf], 3 * self.n_feet, 3)

    def get_suf_slack(self, i):
        return self.U_opt[i][-1]

    def print_layout(self):
        print("SUF variable layout:")
        for i in range(self.nodes):
            parts = {
                "a": (0, self.na_opt),
                "forces": (self.f_idx, self.nf),
                "tau": (self.tau_idx, self.nj if i < self.tau_nodes else 0),
                "rho": (self.suf_idx[i], 1 if i < self.suf_nodes else 0),
                "K_lambda": (self.suf_idx[i] + 1, self.nk_suf if i < self.suf_nodes else 0),
                "slack": (self.nu_opt[i] - 1, 1 if i < self.suf_nodes else 0),
            }
            assert self.get_forces(i).numel() == self.nf
            assert self.get_tau(i).numel() == self.nj
            if i < self.suf_nodes:
                assert self.get_rho(i).numel() == 1
                assert self.get_K_lambda(i).shape == (3 * self.n_feet, 3)
            print(" node", i, "nu=", self.nu_opt[i], "tau=", i < self.tau_nodes,
                  "suf=", i < self.suf_nodes, parts)

    def embed_nominal_stacked(self, nominal_x):
        """Insert rho=K=0 into an interleaved baseline RNEA candidate."""
        nominal_x = np.array(nominal_x).reshape(-1)
        embedded = []
        idx = 0
        for i in range(self.nodes):
            size = self.ndx_opt + self.nu_rnea[i]
            stage = nominal_x[idx:idx+size]
            if stage.size != size:
                raise ValueError("nominal stacked solution has the wrong layout")
            idx += size
            embedded.append(stage)
            if i < self.suf_nodes:
                embedded.append(np.concatenate(([0.0], np.zeros(self.nk_suf),
                                                [max(self.suf_min, 0.0)])))
        embedded.append(nominal_x[idx:idx+self.ndx_opt])
        idx += self.ndx_opt
        if idx != nominal_x.size:
            raise ValueError("nominal stacked solution has the wrong length")
        return np.concatenate(embedded)

    def support_range_diagnostic(self, q, contacts):
        contacts = np.asarray(contacts).reshape(self.n_feet)
        mask = np.repeat(contacts, 3)
        J_s = np.array(self.support_jacobian(q))
        J_d = np.array(self.disturbance_jacobian(q))
        H = J_s.T[:6, :] @ np.diag(mask)
        E = J_d.T[:6, :]
        singular_values = np.linalg.svd(H, compute_uv=False)
        tolerance = max(H.shape) * np.finfo(float).eps * singular_values[0]
        rank = int(np.sum(singular_values > tolerance))
        residual = np.linalg.norm((np.eye(6) - H @ np.linalg.pinv(H)) @ E)
        return singular_values, rank, residual

    def fixed_state_box_suf(self, q, foot_forces, tau, contacts):
        """Solve the conservative single-node SUF LP for numeric diagnostics."""
        contacts = np.asarray(contacts).reshape(self.n_feet)
        foot_forces = np.asarray(foot_forces).reshape(3 * self.n_feet)
        tau = np.asarray(tau).reshape(self.nj)
        rows = 3 * self.n_feet
        variables = 1 + rows * 3
        J_s_t = np.array(self.support_jacobian(q)).T
        J_d_t = np.array(self.disturbance_jacobian(q)).T

        def k_index(row, column):
            return 1 + column * rows + row

        A_eq, b_eq = [], []
        for base_row in range(6):
            for column in range(3):
                equation = np.zeros(variables)
                equation[0] = J_d_t[base_row, column]
                for row in range(rows):
                    equation[k_index(row, column)] = J_s_t[base_row, row] * contacts[row // 3]
                A_eq.append(equation)
                b_eq.append(0.0)
        for foot in range(self.n_feet):
            if contacts[foot] == 0:
                for row in range(3 * foot, 3 * foot + 3):
                    for column in range(3):
                        equation = np.zeros(variables)
                        equation[k_index(row, column)] = 1
                        A_eq.append(equation)
                        b_eq.append(0.0)

        A_ub, b_ub = [], []
        tau_limit = self.robot.joint_torque_max - self.suf_torque_margin
        for joint in range(self.nj):
            margin = min(tau_limit[joint] - tau[joint], tau_limit[joint] + tau[joint])
            for column in range(3):
                response = np.zeros(variables)
                response[0] = -J_d_t[6 + joint, column]
                for row in range(rows):
                    response[k_index(row, column)] = -J_s_t[6 + joint, row] * contacts[row // 3]
                A_ub.extend((response, -response))
                b_ub.extend((margin / np.sqrt(3), margin / np.sqrt(3)))

        friction_rows = [np.array(row).reshape(3) for row in self.friction_pyramid_rows()]
        for foot in range(self.n_feet):
            if contacts[foot] == 0:
                continue
            force = foot_forces[3*foot:3*foot+3]
            for friction_row in friction_rows:
                margin = -friction_row @ force - self.suf_friction_margin
                for column in range(3):
                    response = np.zeros(variables)
                    for local_row in range(3):
                        response[k_index(3 * foot + local_row, column)] = friction_row[local_row]
                    A_ub.extend((response, -response))
                    b_ub.extend((margin / np.sqrt(3), margin / np.sqrt(3)))

        objective = np.zeros(variables)
        objective[0] = -1
        return linprog(
            objective,
            A_ub=np.array(A_ub), b_ub=np.array(b_ub),
            A_eq=np.array(A_eq), b_eq=np.array(b_eq),
            bounds=[(0, None)] + [(None, None)] * (variables - 1),
            method="highs",
        )

    def get_suf_from_stacked(self, sol_x, node=0):
        if node >= self.suf_nodes:
            raise ValueError("node does not contain SUF variables")

        idx = sum(
            self.ndx_opt + self.nu_opt[j]
            for j in range(node)
        )
        idx += self.ndx_opt + self.suf_idx[node]
        return float(np.array(sol_x[idx]).squeeze())

    def get_suf_values_from_stacked(self, sol_x):
        return np.array([
            self.get_suf_from_stacked(sol_x, node=i)
            for i in range(self.suf_nodes)
        ])

    def get_tau_sol(self, i):
        return self.U_prev[i][self.tau_idx:self.tau_idx+self.nj]

    def warm_start_variables(self):
        if self.warm_start_mode == "contact_aware" and self.warm_start_context is not None:
            super().warm_start_variables()
            return

        # Previous solution for dx
        if self.DX_prev is not None:
            for i in range(self.nodes + 1):
                self.opti.set_initial(self.DX_opt[i], self.DX_prev[i])

        # Previous solution for acc, tau and SUF variables
        # Tracking target for f (gravity compensation)
        if self.U_prev is not None:
            contact_schedule = self.opti.value(self.contact_schedule)

            for i in range(self.nodes):
                f_des = self.opti.value(self.f_des)
                for j in range(self.n_feet):
                    if contact_schedule[j, i] == 0:
                        f_des[3*j:3*j+3] = [0] * 3

                if self.arm_ee_frame:
                    f_des[3*self.n_feet:] = self.opti.value(self.arm_force_des)

                u_prev = self.U_prev[i]
                a_prev = u_prev[:self.na_opt]
                u_warm = ca.vertcat(a_prev, f_des)

                if i < self.tau_nodes:
                    tau_prev = u_prev[self.tau_idx:self.tau_idx+self.nj]
                    u_warm = ca.vertcat(u_warm, tau_prev)

                if i < self.suf_nodes:
                    u_suf = np.array(u_prev[self.suf_idx[i]:]).flatten()
                    K_lambda = u_suf[1:1+self.nk_suf].reshape(
                        (3 * self.n_feet, 3), order="F"
                    )
                    for j in range(self.n_feet):
                        if contact_schedule[j, i] == 0:
                            K_lambda[3*j:3*j+3, :] = 0
                    u_suf[1:1+self.nk_suf] = K_lambda.reshape(-1, order="F")
                    u_warm = ca.vertcat(u_warm, u_suf)

                self.opti.set_initial(self.U_opt[i], u_warm)

        if self.lam_g is not None:
            self.opti.set_initial(self.opti.lam_g, self.lam_g)

    def _append_suf_warm_start(self, i, u_warm, context, source,
                               current_contacts, old_contacts, q):
        if i >= self.suf_nodes:
            return u_warm

        u_suf = np.concatenate((
            [0.0], np.zeros(self.nk_suf), [max(self.suf_min, 0.0)]
        ))
        if source < self.suf_nodes and np.array_equal(current_contacts, old_contacts):
            previous = context["inputs"][source]
            previous_suf = previous[self.suf_idx[source]:].copy()
            K_lambda = previous_suf[1:1+self.nk_suf].reshape(
                (3 * self.n_feet, 3), order="F"
            )
            K_lambda[np.repeat(current_contacts == 0, 3), :] = 0
            rho = previous_suf[0]
            J_s = np.array(self.support_jacobian(q))
            J_d = np.array(self.disturbance_jacobian(q))
            residual = J_s.T[:6, :] @ K_lambda + J_d.T[:6, :] * rho
            if np.linalg.norm(residual, ord=np.inf) < 1e-6:
                previous_suf[1:1+self.nk_suf] = K_lambda.reshape(-1, order="F")
                u_suf = previous_suf
        return np.concatenate((u_warm, u_suf))

    def retract_opti_sol(self, retract_all=True):
        tau_idx = len(self.tau_sol)
        super().retract_opti_sol(retract_all)
        self._trim_tau_solution(tau_idx)
        self._store_suf_solution(retract_all)

    def retract_stacked_sol(self, sol_x, retract_all=True):
        tau_idx = len(self.tau_sol)
        super().retract_stacked_sol(sol_x, retract_all)
        self._trim_tau_solution(tau_idx)
        self._store_suf_solution(retract_all)

    def _trim_tau_solution(self, start):
        for i in range(start, len(self.tau_sol)):
            self.tau_sol[i] = self.tau_sol[i][:self.nj]

    def _store_suf_solution(self, retract_all):
        nodes = self.suf_nodes if retract_all else 1
        for i in range(nodes):
            u_suf = np.array(self.U_prev[i][self.suf_idx[i]:]).flatten()
            self.suf_sol.append(u_suf[0])
            self.suf_slack_sol.append(u_suf[-1])

    def compile_solution(self, num_steps=3):
        # Compile the first num_steps of the solution, to easily load on hardware
        sol_size = sum(self.ndx_opt + self.nu_opt[i] for i in range(num_steps))
        sol_x = ca.MX.sym("sol_x", sol_size)
        x_init = ca.MX.sym("x_init", self.nx)

        q_sol, v_sol, a_sol, forces_sol, tau_sol = [], [], [], [], []
        idx = 0

        for i in range(num_steps):
            nx_opt = self.ndx_opt + self.nu_opt[i]
            sol = sol_x[idx:idx+nx_opt]
            idx += nx_opt

            dx_sol = sol[:self.ndx_opt]
            u_sol = sol[self.ndx_opt:]
            x_sol = self.dyn.state_integrate()(x_init, dx_sol)

            q_sol.append(x_sol[:self.nq])
            v_sol.append(x_sol[self.nq:])
            a_sol.append(u_sol[:self.na_opt])
            forces_sol.append(u_sol[self.f_idx:self.tau_idx])
            tau_sol.append(u_sol[self.tau_idx:self.tau_idx+self.nj])

        retract_function = ca.Function(
            "retract_solution",
            [sol_x, x_init],
            [
                ca.horzcat(*q_sol).T,
                ca.horzcat(*v_sol).T,
                ca.horzcat(*a_sol).T,
                ca.horzcat(*forces_sol).T,
                ca.horzcat(*tau_sol).T,
            ],
            ["sol_x", "x_init"],
            ["q", "v", "a", "forces", "tau"],
        )
        retract_function.generate("retract_solution.c")
