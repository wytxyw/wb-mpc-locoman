from __future__ import annotations

from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from robustness.suf_problem2 import analyze_suf
from roloma.model import RoLoMaModel
from roloma.problem1 import solve_problem1
from roloma.problem3 import (
    Problem3ObjectiveWeights,
    Problem3Options,
    Problem3Transcription,
    compare_problem1_and_problem3,
    problem2_options_from_problem3,
    result_meets_problem3_acceptance,
    solve_problem3,
    write_problem3_artifacts,
)
from tasks.problem1 import load_problem1_config
from tasks.problem3 import load_problem3_config


STATIC_CONFIG = Path("tasks/configs/problem1_static.json")
QUASISTATIC_CONFIG = Path("tasks/configs/problem1_quasistatic_4s.json")
PROBLEM3_CONFIG = Path("tasks/configs/problem3_quasistatic_4s.json")


class Problem3StaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        cls.task, cls.problem1_options, cls.problem1_config = (
            load_problem1_config(STATIC_CONFIG, cls.model)
        )
        cls.problem3_options = Problem3Options()
        cls.problem1 = solve_problem1(
            cls.model, cls.task, cls.problem1_options
        )
        cls.problem2 = analyze_suf(
            cls.model,
            cls.problem1,
            cls.task,
            problem2_options_from_problem3(cls.problem3_options),
        )
        cls.problem3 = solve_problem3(
            cls.model,
            cls.task,
            cls.problem1_options,
            cls.problem3_options,
            warm_start=cls.problem1,
            warm_start_suf=cls.problem2,
        )

    def test_joint_variables_solver_and_shared_residuals(self):
        transcription = Problem3Transcription(
            self.model,
            self.task,
            self.problem1_options,
            self.problem3_options,
            warm_start=self.problem1,
            warm_start_suf=self.problem2,
        )
        self.assertEqual(transcription.rho_scaled.shape, (1, 1))
        self.assertEqual(transcription.K_scaled.shape, (36, 1))
        self.assertTrue(self.problem3.trajectory.solver.success)
        self.assertEqual(
            self.problem3.trajectory.solver.status, "Solve_Succeeded"
        )
        self.assertTrue(
            result_meets_problem3_acceptance(
                self.problem3,
                self.problem1_options,
                self.problem3_options,
            )
        )
        self.assertGreaterEqual(self.problem3.suf.rho[0], -1e-9)
        self.assertLessEqual(
            self.problem3.suf.residuals.maximum_base_equilibrium_residual,
            1e-6,
        )
        self.assertLessEqual(
            self.problem3.suf.residuals.maximum_torque_robustness_violation,
            1e-6,
        )
        self.assertLessEqual(
            self.problem3.suf.residuals.maximum_friction_robustness_violation,
            1e-6,
        )

    def test_fixed_trajectory_reduces_exactly_to_problem2(self):
        reduced = solve_problem3(
            self.model,
            self.task,
            self.problem1_options,
            self.problem3_options,
            fixed_trajectory=self.problem1,
        )
        np.testing.assert_allclose(reduced.suf.rho, self.problem2.rho, atol=1e-8)
        np.testing.assert_allclose(
            reduced.suf.K_lambda, self.problem2.K_lambda, atol=1e-8
        )
        np.testing.assert_array_equal(reduced.trajectory.q, self.problem1.q)

    def test_zero_suf_weight_is_problem1_consistent(self):
        options = replace(
            self.problem3_options,
            objective=Problem3ObjectiveWeights(
                suf_weight=0.0,
                torque_regularization_weight=(
                    self.problem1_options.regularization.torque_weight
                ),
                contact_force_regularization_weight=(
                    self.problem1_options.regularization.contact_force_weight
                ),
            ),
        )
        result = solve_problem3(
            self.model,
            self.task,
            self.problem1_options,
            options,
            warm_start=self.problem1,
            warm_start_suf=self.problem2,
        )
        self.assertTrue(result.trajectory.solver.success)
        self.assertLessEqual(
            abs(
                result.trajectory.solver.objective_value
                - self.problem1.solver.objective_value
            ),
            1e-6,
        )
        self.assertLessEqual(
            np.max(np.abs(result.trajectory.tau - self.problem1.tau)),
            1e-4,
        )
        self.assertLessEqual(result.trajectory.residuals.primal_feasibility, 1e-6)

    def test_objective_contributions_and_artifacts(self):
        objective = self.problem3.objective
        self.assertAlmostEqual(
            objective.total,
            objective.weighted_suf
            + objective.weighted_torque_regularization
            + objective.weighted_contact_force_regularization,
            places=12,
        )
        self.assertAlmostEqual(
            objective.total,
            self.problem3.trajectory.solver.objective_value,
            places=10,
        )
        with tempfile.TemporaryDirectory() as directory:
            output_dir = Path(directory)
            options = replace(
                self.problem3_options,
                solver_log_path=str(output_dir / "solver.log"),
            )
            write_problem3_artifacts(
                output_dir,
                self.problem3,
                self.task,
                self.problem1_options,
                options,
                source_config={"name": "problem3_static_test"},
                source_config_path="unit-test",
            )
            expected = {
                "config.json",
                "manifest.json",
                "objective_contributions.json",
                "raw_result.npz",
                "residuals.json",
                "solver.log",
                "suf_curve.png",
            }
            self.assertEqual(
                {path.name for path in output_dir.iterdir()}, expected
            )
            manifest = json.loads((output_dir / "manifest.json").read_text())
            self.assertTrue(manifest["accepted"])
            self.assertEqual(
                manifest["objective_contributions"], objective.to_dict()
            )
            with np.load(output_dir / "raw_result.npz") as arrays:
                self.assertEqual(arrays["rho"].shape, (1,))
                self.assertEqual(arrays["K_lambda"].shape, (1, 12, 3))

    def test_config_contains_every_objective_weight(self):
        task_config, options, config = load_problem3_config(PROBLEM3_CONFIG)
        self.assertEqual(task_config, QUASISTATIC_CONFIG)
        self.assertEqual(
            set(config["objective"]),
            {
                "suf_weight",
                "torque_regularization_weight",
                "contact_force_regularization_weight",
            },
        )
        self.assertEqual(options.objective.suf_weight, 1.0)
        self.assertEqual(options.objective.torque_regularization_weight, 0.0)


class Problem3QuasistaticComparisonTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = RoLoMaModel()
        task_path, cls.problem3_options, _ = load_problem3_config(
            PROBLEM3_CONFIG
        )
        cls.task, cls.problem1_options, _ = load_problem1_config(
            task_path, cls.model
        )
        cls.problem1 = solve_problem1(
            cls.model, cls.task, cls.problem1_options
        )
        p2_options = problem2_options_from_problem3(cls.problem3_options)
        cls.problem1_suf = analyze_suf(
            cls.model, cls.problem1, cls.task, p2_options
        )
        cls.problem3 = solve_problem3(
            cls.model,
            cls.task,
            cls.problem1_options,
            cls.problem3_options,
            warm_start=cls.problem1,
            warm_start_suf=cls.problem1_suf,
        )
        cls.problem3_independent = analyze_suf(
            cls.model,
            cls.problem3.trajectory,
            cls.task,
            p2_options,
        )
        cls.problem3_repeat = solve_problem3(
            cls.model,
            cls.task,
            cls.problem1_options,
            cls.problem3_options,
            warm_start=cls.problem1,
            warm_start_suf=cls.problem1_suf,
        )
        cls.comparison = compare_problem1_and_problem3(
            cls.model,
            cls.task,
            cls.problem1,
            cls.problem1_suf,
            cls.problem3,
            cls.problem3_independent,
            cls.problem1_options,
            cls.problem3_options,
            cls.problem3_repeat,
        )

    def test_same_task_feasibility_and_independent_suf_gates(self):
        gates = self.comparison["gates"]
        self.assertTrue(gates["problem1_feasible"])
        self.assertTrue(gates["problem3_feasible"])
        self.assertTrue(gates["joint_independent_passed"])
        self.assertTrue(gates["nonworse_sum_rho_passed"])
        self.assertTrue(gates["deterministic_repeat_passed"])
        self.assertTrue(self.comparison["correctness_and_nonworse_passed"])

    def test_predefined_one_percent_improvement_is_not_fabricated(self):
        self.assertFalse(self.comparison["strong_improvement_supported"])
        self.assertEqual(self.comparison["phase_status"], "PARTIALLY VERIFIED")
        self.assertLess(
            abs(self.comparison["robustness"]["improvement_fraction"]),
            1e-10,
        )

    def test_independent_and_joint_values_and_repeat(self):
        self.assertLessEqual(
            self.comparison["robustness"][
                "joint_independent_max_abs_difference_n"
            ],
            self.problem3_options.comparison.joint_independent_rho,
        )
        self.assertLessEqual(
            self.comparison["deterministic_repeat"][
                "maximum_absolute_difference"
            ],
            self.problem3_options.comparison.deterministic_repeat,
        )


if __name__ == "__main__":
    unittest.main()
