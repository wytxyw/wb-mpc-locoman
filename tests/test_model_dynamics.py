from __future__ import annotations

import unittest

import numpy as np
import pinocchio as pin

from roloma.model import RoLoMaModel


class RoLoMaModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.adapter = RoLoMaModel()

    def test_six_axis_dimensions_and_frames(self):
        model = self.adapter
        self.assertEqual((model.nq, model.nv, model.nj), (25, 24, 18))
        self.assertEqual(model.foot_force_dim, 12)
        self.assertEqual(model.selection_matrix.shape, (18, 24))
        self.assertEqual(
            tuple(
                model.model.frames[index].name
                for index in model.foot_frame_ids
            ),
            model.foot_names,
        )
        self.assertEqual(
            model.model.frames[model.end_effector_frame_id].name,
            "gripperCenter",
        )

    def test_manifold_round_trip(self):
        rng = np.random.default_rng(4)
        tangent = rng.normal(scale=1e-3, size=self.adapter.nv)
        integrated = self.adapter.integrate_numeric(
            self.adapter.q0, tangent
        )
        recovered = self.adapter.difference_numeric(
            self.adapter.q0, integrated
        )
        self.assertLessEqual(np.max(np.abs(recovered - tangent)), 1e-10)
        self.assertAlmostEqual(
            np.linalg.norm(integrated[3:7]), 1.0, places=12
        )

    def test_rnea_matches_matrix_identity_and_force_sign(self):
        adapter = self.adapter
        rng = np.random.default_rng(7)
        q = adapter.integrate_numeric(
            adapter.q0, rng.normal(scale=1e-2, size=adapter.nv)
        )
        velocity = rng.normal(scale=0.05, size=adapter.nv)
        acceleration = rng.normal(scale=0.1, size=adapter.nv)
        forces = rng.normal(scale=3.0, size=adapter.foot_force_dim)
        forces[2::3] += 180.0

        data = adapter.model.createData()
        mass_upper = np.asarray(pin.crba(adapter.model, data, q))
        mass = np.triu(mass_upper) + np.triu(mass_upper, 1).T
        nonlinear = np.asarray(
            pin.nonLinearEffects(adapter.model, data, q, velocity)
        )
        support = adapter.support_jacobian_numeric(q)
        expected = mass @ acceleration + nonlinear - support.T @ forces
        actual = np.asarray(
            adapter.inverse_dynamics(q, velocity, acceleration, forces)
        ).reshape(-1)
        self.assertLessEqual(np.max(np.abs(actual - expected)), 1e-8)

        zero_force = np.zeros(adapter.foot_force_dim)
        no_contact = np.asarray(
            adapter.inverse_dynamics(q, velocity, acceleration, zero_force)
        ).reshape(-1)
        self.assertLessEqual(
            np.max(np.abs((actual - no_contact) + support.T @ forces)),
            1e-8,
        )

    def test_foot_jacobian_finite_difference(self):
        adapter = self.adapter
        q = adapter.q0
        jacobian = adapter.support_jacobian_numeric(q)[:3, :]
        epsilon = 1e-6
        finite_difference = np.zeros((3, adapter.nv))
        for index in range(adapter.nv):
            tangent = np.zeros(adapter.nv)
            tangent[index] = epsilon
            displaced_positive = adapter.integrate_numeric(q, tangent)
            displaced_negative = adapter.integrate_numeric(q, -tangent)
            position_positive = adapter.foot_positions_numeric(
                displaced_positive
            )[0]
            position_negative = adapter.foot_positions_numeric(
                displaced_negative
            )[0]
            finite_difference[:, index] = (
                position_positive - position_negative
            ) / (2.0 * epsilon)
        self.assertLessEqual(
            np.max(np.abs(jacobian - finite_difference)), 1e-8
        )

    def test_end_effector_disturbance_sign(self):
        adapter = self.adapter
        q = adapter.q0
        velocity = np.zeros(adapter.nv)
        acceleration = np.zeros(adapter.nv)
        foot_forces = np.zeros(adapter.foot_force_dim)
        disturbance = np.array([3.0, -4.0, 5.0])
        nominal = np.asarray(
            adapter.inverse_dynamics(
                q, velocity, acceleration, foot_forces
            )
        ).reshape(-1)
        disturbed = np.asarray(
            adapter.inverse_dynamics_with_disturbance(
                q,
                velocity,
                acceleration,
                foot_forces,
                disturbance,
            )
        ).reshape(-1)
        jacobian = adapter.end_effector_jacobian_numeric(q)
        self.assertLessEqual(
            np.max(
                np.abs(
                    (disturbed - nominal) + jacobian.T @ disturbance
                )
            ),
            1e-8,
        )

    def test_end_effector_orientation_error(self):
        adapter = self.adapter
        rotation = np.asarray(adapter.end_effector_rotation(adapter.q0))
        zero_error = np.asarray(
            adapter.end_effector_orientation_error(adapter.q0, rotation)
        ).reshape(-1)
        self.assertLessEqual(np.max(np.abs(zero_error)), 1e-12)

        angle = 0.1
        target = rotation @ pin.exp3(np.array([0.0, 0.0, angle]))
        error = np.asarray(
            adapter.end_effector_orientation_error(adapter.q0, target)
        ).reshape(-1)
        self.assertAlmostEqual(np.linalg.norm(error), angle, places=10)


if __name__ == "__main__":
    unittest.main()
