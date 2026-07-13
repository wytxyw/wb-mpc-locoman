from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from roloma.model import RoLoMaModel
from roloma.problem1 import (
    Problem1Transcription,
    solve_problem1,
    validate_result,
    write_problem1_artifacts,
)
from tasks.problem1 import load_problem1_config


STATIC_CONFIG = Path("tasks/configs/problem1_static.json")
QUASISTATIC_CONFIG = Path("tasks/configs/problem1_quasistatic_4s.json")


class Problem1StaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        cls.task, cls.options, cls.config = load_problem1_config(
            STATIC_CONFIG, cls.model
        )
        cls.transcription = Problem1Transcription(
            cls.model, cls.task, cls.options
        )
        cls.result = solve_problem1(cls.model, cls.task, cls.options)

    def test_problem1_variable_shapes(self):
        transcription = self.transcription
        self.assertEqual(transcription.q.shape, (25, 2))
        self.assertEqual(transcription.v.shape, (24, 2))
        self.assertEqual(transcription.a.shape, (24, 1))
        self.assertEqual(transcription.tau.shape, (18, 1))
        self.assertEqual(transcription.contact_forces.shape, (12, 1))

    def test_problem1_static_solver_reports_success(self):
        self.assertTrue(self.result.solver.success, self.result.solver)
        self.assertEqual(self.result.solver.status, "Solve_Succeeded")

    def test_semi_implicit_rnea_and_bounds_residuals(self):
        residuals = validate_result(
            self.model, self.task, self.result, self.options
        )
        self.assertLessEqual(residuals.maximum_configuration_defect, 1e-6)
        self.assertLessEqual(residuals.maximum_velocity_defect, 1e-6)
        self.assertLessEqual(residuals.maximum_inverse_dynamics_residual, 1e-6)
        self.assertLessEqual(residuals.maximum_joint_limit_violation, 1e-6)
        self.assertLessEqual(residuals.maximum_velocity_limit_violation, 1e-6)
        self.assertLessEqual(residuals.maximum_torque_limit_violation, 1e-6)
        self.assertLessEqual(
            residuals.maximum_friction_constraint_violation, 1e-6
        )

    def test_stance_hand_and_boundary_constraints(self):
        residuals = self.result.residuals
        self.assertLessEqual(residuals.stance_foot_position_error, 1e-5)
        self.assertLessEqual(residuals.end_effector_position_error, 1e-4)
        self.assertLessEqual(residuals.end_effector_orientation_error, 1e-3)
        self.assertLessEqual(residuals.boundary_velocity_norm, 1e-6)
        self.assertLessEqual(residuals.maximum_quaternion_norm_error, 1e-8)

    def test_result_serialization_and_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            output_dir = Path(directory)
            options = replace(
                self.options,
                solver_log_path=str(output_dir / "solver.log"),
            )
            write_problem1_artifacts(
                output_dir,
                self.result,
                self.task,
                options,
                source_config=self.config,
                source_config_path=str(STATIC_CONFIG),
            )
            expected = {
                "manifest.json",
                "config.json",
                "residuals.json",
                "raw_result.npz",
                "solver.log",
            }
            self.assertEqual({path.name for path in output_dir.iterdir()}, expected)
            manifest = json.loads((output_dir / "manifest.json").read_text())
            self.assertTrue(manifest["success"])
            self.assertEqual(manifest["method"], "roloma_nlp_problem_1")
            self.assertEqual(len(manifest["outputs"]), 4)
            with np.load(output_dir / "raw_result.npz") as arrays:
                self.assertEqual(arrays["q"].shape, (2, 25))
                self.assertEqual(arrays["lambda"].shape, (1, 4, 3))


class Problem1QuasistaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        cls.task, cls.options, _ = load_problem1_config(
            QUASISTATIC_CONFIG, cls.model
        )
        cls.result = solve_problem1(cls.model, cls.task, cls.options)

    def test_nontrivial_hard_pose_trajectory_converges(self):
        result = self.result
        residuals = result.residuals
        self.assertTrue(result.solver.success, result.solver)
        self.assertEqual(result.solver.status, "Solve_Succeeded")
        self.assertGreater(
            np.max(np.abs(result.q[-1, 19:] - result.q[0, 19:])), 0.05
        )
        self.assertLessEqual(residuals.maximum_equality_residual, 1e-6)
        self.assertLessEqual(residuals.maximum_inequality_violation, 1e-6)
        self.assertLessEqual(residuals.fixed_base_configuration_error, 1e-8)
        self.assertLessEqual(residuals.stance_foot_position_error, 1e-5)
        self.assertLessEqual(residuals.end_effector_position_error, 1e-4)
        self.assertLessEqual(residuals.end_effector_orientation_error, 1e-3)
        self.assertLessEqual(residuals.boundary_velocity_norm, 1e-6)


if __name__ == "__main__":
    unittest.main()
