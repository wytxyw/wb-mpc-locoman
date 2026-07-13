from __future__ import annotations

from dataclasses import replace
from pathlib import Path
import tempfile
import unittest

import numpy as np
from scipy.optimize import linprog

from robustness.suf_problem2 import (
    Problem2Options,
    analyze_suf,
    load_suf_artifacts,
    reconstruct_k_tau,
    result_meets_problem2_acceptance,
    validate_suf_result,
    write_suf_artifacts,
)
from roloma.constraints import friction_pyramid
from roloma.model import RoLoMaModel
from roloma.problem1 import solve_problem1, write_problem1_artifacts
from tasks.problem1 import load_problem1_config
from tasks.spec import ContactSchedule, TaskSpec


STATIC_CONFIG = Path("tasks/configs/problem1_static.json")
QUASISTATIC_CONFIG = Path("tasks/configs/problem1_quasistatic_4s.json")


def _sampled_directional_limits(
    model: RoLoMaModel,
    trajectory,
    task: TaskSpec,
    directions: np.ndarray,
) -> np.ndarray:
    """Independent APPROXIMATION oracle; this is not the formal SUF solver."""
    support = model.support_jacobian_numeric(trajectory.q[0])
    end_effector = model.end_effector_jacobian_numeric(trajectory.q[0])
    torque_matrix = np.vstack((np.eye(model.nj), -np.eye(model.nj)))
    torque_bound = np.concatenate(
        (model.joint_torque_limit, model.joint_torque_limit)
    )
    friction_matrix = np.zeros((20, model.foot_force_dim))
    for foot in range(4):
        block, _ = friction_pyramid(task.friction_coefficients[foot])
        friction_matrix[
            5 * foot : 5 * (foot + 1),
            3 * foot : 3 * (foot + 1),
        ] = block

    # x = [directional magnitude, delta_lambda(12), delta_tau(18)].
    variable_count = 1 + model.foot_force_dim + model.nj
    objective = np.zeros(variable_count)
    objective[0] = -1.0
    inequality_matrix = np.zeros((36 + 20, variable_count))
    inequality_matrix[:36, 1 + model.foot_force_dim :] = torque_matrix
    inequality_matrix[36:, 1 : 1 + model.foot_force_dim] = friction_matrix
    inequality_bound = np.concatenate(
        (
            torque_bound - torque_matrix @ trajectory.tau[0],
            -friction_matrix @ trajectory.contact_forces[0].reshape(-1),
        )
    )
    equality_matrix = np.zeros((model.nv, variable_count))
    equality_matrix[:, 1 : 1 + model.foot_force_dim] = support.T
    equality_matrix[:, 1 + model.foot_force_dim :] = model.selection_matrix.T
    values = []
    for direction in directions:
        directional_equality = equality_matrix.copy()
        directional_equality[:, 0] = end_effector.T @ direction
        solution = linprog(
            objective,
            A_ub=inequality_matrix,
            b_ub=inequality_bound,
            A_eq=directional_equality,
            b_eq=np.zeros(model.nv),
            bounds=[(0.0, None)] + [(None, None)] * (variable_count - 1),
            method="highs",
        )
        if not solution.success:
            raise AssertionError(solution.message)
        values.append(solution.x[0])
    return np.asarray(values)


def _fibonacci_sphere(count: int) -> np.ndarray:
    index = np.arange(count, dtype=float)
    z = 1.0 - 2.0 * (index + 0.5) / count
    azimuth = np.pi * (3.0 - np.sqrt(5.0)) * index
    radius = np.sqrt(1.0 - z * z)
    return np.column_stack(
        (radius * np.cos(azimuth), radius * np.sin(azimuth), z)
    )


class Problem2StaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        cls.task, cls.problem1_options, cls.problem1_config = (
            load_problem1_config(STATIC_CONFIG, cls.model)
        )
        cls.trajectory = solve_problem1(
            cls.model, cls.task, cls.problem1_options
        )
        cls.options = Problem2Options()
        cls.result = analyze_suf(
            cls.model, cls.trajectory, cls.task, cls.options
        )

    def test_shapes_solver_and_paper_residuals(self):
        result = self.result
        self.assertEqual(result.rho.shape, (1,))
        self.assertEqual(result.K_lambda.shape, (1, 12, 3))
        self.assertEqual(result.K_tau.shape, (1, 18, 3))
        self.assertEqual(result.time.shape, (1,))
        self.assertTrue(result.solver.success, result.solver)
        self.assertEqual(result.solver.status, "Solve_Succeeded")
        self.assertGreaterEqual(result.rho[0], -1e-9)
        self.assertTrue(result_meets_problem2_acceptance(result, self.options))
        residuals = validate_suf_result(
            self.model,
            self.trajectory,
            self.task,
            result,
            self.options,
        )
        self.assertLessEqual(residuals.maximum_base_equilibrium_residual, 1e-6)
        self.assertLessEqual(residuals.maximum_torque_robustness_violation, 1e-6)
        self.assertLessEqual(
            residuals.maximum_friction_robustness_violation, 1e-6
        )

    def test_analytic_matrix_fixture_has_unit_suf(self):
        # B K_lambda + E rho = 0 forces the first three response rows to
        # -rho*I. Symmetric unit row bounds then give the analytic rho*=1.
        support = np.zeros((12, 24))
        support[:6, :6] = np.eye(6)
        end_effector = np.zeros((3, 24))
        end_effector[:, :3] = np.eye(3)
        rho = 1.0
        K_lambda = np.zeros((12, 3))
        K_lambda[:3] = -np.eye(3)
        base = (
            support[:, :6].T @ K_lambda
            + end_effector[:, :6].T * rho
        )
        np.testing.assert_allclose(base, 0.0, atol=0.0)
        K_tau = reconstruct_k_tau(
            support, end_effector, K_lambda, rho
        )
        np.testing.assert_allclose(K_tau, 0.0, atol=0.0)
        row_matrix = np.vstack((np.eye(3), -np.eye(3)))
        robust_values = np.array(
            [np.linalg.norm(row @ K_lambda[:3]) for row in row_matrix]
        )
        np.testing.assert_allclose(robust_values, np.ones(6), atol=0.0)
        self.assertEqual(float(np.min(1.0 / robust_values)), 1.0)

    def test_fixed_trajectory_is_not_modified(self):
        fixed_arrays = {
            name: np.array(getattr(self.trajectory, name), copy=True)
            for name in (
                "time",
                "q",
                "v",
                "a",
                "tau",
                "contact_forces",
                "contact_active",
                "foot_targets",
            )
        }
        analyze_suf(self.model, self.trajectory, self.task, self.options)
        for name, expected in fixed_arrays.items():
            np.testing.assert_array_equal(getattr(self.trajectory, name), expected)

    def test_lower_friction_does_not_increase_controlled_static_suf(self):
        # Large torque limits isolate a friction-limited static fixture.
        nominal = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            replace(self.options, torque_limit_scale=10.0),
        )
        reduced = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            replace(
                self.options,
                torque_limit_scale=10.0,
                friction_coefficient_scale=0.5,
            ),
        )
        self.assertLessEqual(reduced.rho[0], nominal.rho[0] + 1e-6)
        self.assertLess(reduced.rho[0], nominal.rho[0] - 1.0)

    def test_lower_torque_limit_does_not_increase_controlled_static_suf(self):
        # Large friction coefficients isolate a torque-limited static fixture.
        nominal = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            replace(self.options, friction_coefficient_scale=10.0),
        )
        reduced = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            replace(
                self.options,
                friction_coefficient_scale=10.0,
                torque_limit_scale=0.8,
            ),
        )
        self.assertLessEqual(reduced.rho[0], nominal.rho[0] + 1e-6)
        self.assertLess(reduced.rho[0], nominal.rho[0] - 1.0)

    def test_cross_check_against_sampled_direction_lp_oracle(self):
        sampled = _sampled_directional_limits(
            self.model,
            self.trajectory,
            self.task,
            _fibonacci_sphere(800),
        )
        approximate_minimum = float(np.min(sampled))
        # Finite directions form an upper approximation of the worst case.
        self.assertGreaterEqual(approximate_minimum, self.result.rho[0] - 1e-5)
        self.assertLessEqual(approximate_minimum, 1.02 * self.result.rho[0])

    def test_response_rotation_invariance(self):
        angle = 0.43
        rotation = np.array(
            [
                [np.cos(angle), -np.sin(angle), 0.0],
                [np.sin(angle), np.cos(angle), 0.0],
                [0.0, 0.0, 1.0],
            ]
        )
        support = self.model.support_jacobian_numeric(self.trajectory.q[0])
        end_effector = self.model.end_effector_jacobian_numeric(
            self.trajectory.q[0]
        )
        K_lambda_rotated = self.result.K_lambda[0] @ rotation
        K_tau_rotated = reconstruct_k_tau(
            support,
            rotation.T @ end_effector,
            K_lambda_rotated,
            self.result.rho[0],
        )
        np.testing.assert_allclose(
            K_tau_rotated,
            self.result.K_tau[0] @ rotation,
            atol=1e-10,
        )
        base = (
            support[:, :6].T @ K_lambda_rotated
            + (rotation.T @ end_effector[:, :6]).T * self.result.rho[0]
        )
        self.assertLessEqual(np.max(np.abs(base)), 1e-10)

    def test_swing_contact_k_lambda_block_is_zero(self):
        active = np.ones((1, 4), dtype=bool)
        active[0, 0] = False
        positions = self.model.foot_positions_numeric(self.model.q0)
        task = TaskSpec(
            name="problem2_swing_zero_fixture",
            duration=0.2,
            segments=1,
            q_initial=self.model.q0,
            contacts=ContactSchedule(
                active=active,
                foot_targets=np.broadcast_to(positions, (1, 4, 3)),
            ),
            friction_coefficients=np.full(4, 0.7),
        )
        trajectory = solve_problem1(
            self.model, task, self.problem1_options
        )
        result = analyze_suf(self.model, trajectory, task, self.options)
        self.assertTrue(result.solver.success, result.solver)
        self.assertLessEqual(np.max(np.abs(result.K_lambda[0, :3])), 1e-10)
        self.assertLessEqual(
            result.residuals.maximum_swing_k_lambda_residual, 1e-10
        )

    def test_artifacts_manifest_curve_and_hash_checked_load(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            input_dir = root / "problem1"
            output_dir = root / "problem2"
            write_problem1_artifacts(
                input_dir,
                self.trajectory,
                self.task,
                self.problem1_options,
                source_config=self.problem1_config,
                source_config_path=str(STATIC_CONFIG),
            )
            input_hash_before = (input_dir / "raw_result.npz").read_bytes()
            write_suf_artifacts(
                output_dir,
                self.result,
                self.task,
                self.options,
                source_config={
                    "schema_version": 1,
                    "input_trajectory_dir": str(input_dir),
                },
                source_config_path="unit_problem2.json",
                input_trajectory_dir=input_dir,
            )
            self.assertEqual(
                {path.name for path in output_dir.iterdir()},
                {
                    "manifest.json",
                    "config.json",
                    "residuals.json",
                    "raw_result.npz",
                    "solver.log",
                    "suf_curve.png",
                },
            )
            self.assertEqual(
                (input_dir / "raw_result.npz").read_bytes(), input_hash_before
            )
            loaded = load_suf_artifacts(output_dir)
            np.testing.assert_array_equal(loaded.rho, self.result.rho)
            residual_path = output_dir / "residuals.json"
            residual_path.write_text(residual_path.read_text() + " ")
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                load_suf_artifacts(output_dir)


class Problem2TrajectoryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        cls.task, cls.problem1_options, _ = load_problem1_config(
            QUASISTATIC_CONFIG, cls.model
        )
        cls.trajectory = solve_problem1(
            cls.model, cls.task, cls.problem1_options
        )

    def test_node_and_monolithic_solutions_match(self):
        monolithic = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            Problem2Options(solve_mode="monolithic"),
        )
        node = analyze_suf(
            self.model,
            self.trajectory,
            self.task,
            Problem2Options(solve_mode="node"),
        )
        self.assertTrue(monolithic.solver.success, monolithic.solver)
        self.assertTrue(node.solver.success, node.solver)
        self.assertLessEqual(np.max(np.abs(monolithic.rho - node.rho)), 1e-5)
        self.assertEqual(monolithic.rho.shape, (self.task.segments,))
        np.testing.assert_array_equal(monolithic.time, self.trajectory.time[:-1])


if __name__ == "__main__":
    unittest.main()
