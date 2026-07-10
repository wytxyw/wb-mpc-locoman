from __future__ import annotations

import unittest

import numpy as np

from roloma.constraints import (
    bounds_violation,
    contact_basis,
    friction_pyramid,
    friction_violation,
    stack_friction_pyramids,
)
from tasks.spec import ContactSchedule, EndEffectorPoseTarget, TaskSpec


class FrictionPyramidTest(unittest.TestCase):
    def test_direct_contact_basis(self):
        tangent, bitangent, normal = contact_basis(np.array([0.2, 0.0, 1.0]))
        basis = np.column_stack((tangent, bitangent, normal))
        np.testing.assert_allclose(basis.T @ basis, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(basis), 1.0, places=12)

    def test_inside_boundary_and_outside_points(self):
        mu = 0.8
        matrix, bound = friction_pyramid(mu)
        inside = np.array([0.0, 0.0, 100.0])
        boundary = np.array(
            [mu / np.sqrt(2.0), mu / np.sqrt(2.0), 1.0]
        )
        outside = np.array([mu / np.sqrt(2.0) + 0.01, 0.0, 1.0])
        negative_normal = np.array([0.0, 0.0, -1.0])

        self.assertEqual(friction_violation(inside, matrix, bound), 0.0)
        self.assertLessEqual(friction_violation(boundary, matrix, bound), 1e-12)
        self.assertGreater(friction_violation(outside, matrix, bound), 0.0)
        self.assertGreater(
            friction_violation(negative_normal, matrix, bound), 0.0
        )

    def test_stacked_pyramids_and_bounds_violation(self):
        matrix, bound = stack_friction_pyramids(
            np.array([0.4, 0.5, 0.6, 0.7])
        )
        self.assertEqual(matrix.shape, (20, 12))
        self.assertEqual(bound.shape, (20,))
        values = np.array([0.0, 2.0])
        self.assertEqual(
            bounds_violation(values, np.array([-1.0, 0.0]), np.array([1.0, 3.0])),
            0.0,
        )
        self.assertAlmostEqual(
            bounds_violation(values, np.array([0.5, 2.5]), np.array([1.0, 3.0])),
            0.5,
        )


class TaskSpecificationTest(unittest.TestCase):
    def test_full_stance_schedule_and_time_grid(self):
        foot_positions = np.arange(12, dtype=float).reshape(4, 3)
        contacts = ContactSchedule.full_stance(5, foot_positions)
        target = EndEffectorPoseTarget(
            knot=5, position=np.zeros(3), rotation=np.eye(3)
        )
        task = TaskSpec(
            name="unit",
            duration=1.0,
            segments=5,
            q_initial=np.zeros(25),
            contacts=contacts,
            friction_coefficients=np.full(4, 0.7),
            end_effector_targets=(target,),
        )
        self.assertTrue(np.all(task.contacts.active))
        self.assertEqual(task.knots, 6)
        self.assertAlmostEqual(task.step, 0.2)
        np.testing.assert_allclose(task.time, np.linspace(0.0, 1.0, 6))
        self.assertFalse(task.q_initial.flags.writeable)

    def test_schedule_dimension_mismatch_is_rejected(self):
        with self.assertRaises(ValueError):
            ContactSchedule(np.ones((3, 4)), np.zeros((2, 4, 3)))

        contacts = ContactSchedule.full_stance(3, np.zeros((4, 3)))
        with self.assertRaises(ValueError):
            TaskSpec(
                name="bad",
                duration=1.0,
                segments=2,
                q_initial=np.zeros(25),
                contacts=contacts,
                friction_coefficients=np.ones(4),
            )


if __name__ == "__main__":
    unittest.main()
