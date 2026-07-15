from __future__ import annotations

from collections import deque
import unittest

import mujoco
import numpy as np
import pinocchio as pin

from sim_mujoco.low_level_controller import LowLevelController
from sim_mujoco.mpc_runtime import MPCPlan
from sim_mujoco.mujoco_pin_adapter import MujocoPinocchioAdapter
from sim_mujoco.run_closed_loop import (
    MODEL_PATH,
    PHYSICS_PERIOD,
    activate_available_plan,
)
from utils.robot import B2_Z1


class MujocoSimulationTest(unittest.TestCase):
    def setUp(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        self.robot = B2_Z1(reference_pose="standing_with_arm_up", arm_joints=4)
        self.adapter = MujocoPinocchioAdapter(
            self.model,
            self.data,
            self.robot.model,
        )

    def test_model_layout_and_limits(self) -> None:
        expected_names = [
            str(self.robot.model.names[joint_id])
            for joint_id in range(2, self.robot.model.njoints)
        ]
        self.assertEqual((self.model.nq, self.model.nv, self.model.nu), (23, 22, 16))
        self.assertAlmostEqual(self.model.opt.timestep, PHYSICS_PERIOD)

        root_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_JOINT, "root_joint"
        )
        self.assertEqual(self.model.jnt_type[root_id], mujoco.mjtJoint.mjJNT_FREE)
        self.assertEqual(self.model.jnt_qposadr[root_id], 0)
        self.assertEqual(self.model.jnt_dofadr[root_id], 0)

        self.assertEqual([mapping.name for mapping in self.adapter.joints], expected_names)
        self.assertEqual(
            [mapping.qpos_adr for mapping in self.adapter.joints], list(range(7, 23))
        )
        self.assertEqual(
            [mapping.qvel_adr for mapping in self.adapter.joints], list(range(6, 22))
        )
        self.assertEqual(
            [mapping.actuator_id for mapping in self.adapter.joints], list(range(16))
        )
        lower, upper = self.adapter.torque_limits()
        np.testing.assert_allclose(lower, -self.robot.joint_torque_max)
        np.testing.assert_allclose(upper, self.robot.joint_torque_max)
        np.testing.assert_allclose(
            self.model.actuator_forcerange,
            self.model.actuator_ctrlrange,
        )
        np.testing.assert_allclose(self.model.actuator_gear[:, 0], 1.0)

    def test_visual_assets_and_scene_lighting(self) -> None:
        mesh_geoms = [
            geom_id
            for geom_id in range(self.model.ngeom)
            if self.model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_MESH
        ]
        self.assertEqual(self.model.nmesh, 26)
        self.assertEqual(len(mesh_geoms), 26)
        self.assertTrue(all(self.model.geom_group[geom_id] == 1 for geom_id in mesh_geoms))
        self.assertTrue(all(self.model.geom_contype[geom_id] == 0 for geom_id in mesh_geoms))
        self.assertEqual(self.model.ntex, 2)
        self.assertEqual(self.model.nmat, 1)
        self.assertEqual(self.model.nlight, 1)

        floor_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor"
        )
        self.assertGreaterEqual(self.model.geom_matid[floor_id], 0)

    def test_state_round_trip_and_velocity_frames(self) -> None:
        q = self.robot.q0.copy()
        q[3:7] = np.array([0.2, -0.3, 0.1, 0.9])
        q[3:7] /= np.linalg.norm(q[3:7])
        q[7:] += np.linspace(-0.05, 0.05, self.robot.nj)
        v = np.linspace(-0.4, 0.5, self.robot.nv)

        self.adapter.set_pinocchio_state(q, v)
        q_round_trip, v_round_trip = self.adapter.get_pinocchio_state()
        np.testing.assert_allclose(q_round_trip, q, atol=1e-14)
        np.testing.assert_allclose(v_round_trip, v, atol=1e-14)

        qpos_integrated = self.data.qpos.copy()
        mujoco.mj_integratePos(self.model, qpos_integrated, self.data.qvel, 1e-6)
        q_pin_integrated = pin.integrate(self.robot.model, q, v * 1e-6)
        self.adapter.set_pinocchio_state(q_pin_integrated)
        np.testing.assert_allclose(self.data.qpos, qpos_integrated, atol=1e-12)

    def test_torque_validation_and_mapping(self) -> None:
        tau = np.linspace(-10.0, 10.0, self.robot.nj)
        self.adapter.set_joint_torques(tau)
        for value, mapping in zip(tau, self.adapter.joints):
            self.assertAlmostEqual(
                self.data.ctrl[mapping.actuator_id],
                mapping.sign * value / mapping.actuator_gear,
            )
        with self.assertRaises(ValueError):
            self.adapter.set_joint_torques(np.zeros(self.robot.nj - 1))
        invalid = tau.copy()
        invalid[0] = np.nan
        with self.assertRaises(ValueError):
            self.adapter.set_joint_torques(invalid)

    def test_joint_sign_offset_convention(self) -> None:
        name = self.adapter.joints[0].name
        adapter = MujocoPinocchioAdapter(
            self.model,
            self.data,
            self.robot.model,
            joint_conventions={name: (-1.0, 0.2)},
        )
        q = self.robot.q0.copy()
        q[7] = 0.1
        adapter.set_pinocchio_state(q)
        self.assertAlmostEqual(self.data.qpos[7], 0.1)
        q_round_trip, _ = adapter.get_pinocchio_state()
        np.testing.assert_allclose(q_round_trip, q)

    def test_low_level_interpolation_and_delay_queue(self) -> None:
        count = self.robot.nj
        plan = MPCPlan(
            measurement_time=0.0,
            available_time=0.2,
            dts=np.array([0.01, 0.02, 0.03]),
            q=np.zeros((3, count + 7)),
            v=np.zeros((3, count + 6)),
            a=np.zeros((3, count + 6)),
            forces=np.zeros((3, 15)),
            tau=np.zeros((3, count)),
        )
        plan.q[1, 7:] = 1.0
        controller = LowLevelController(
            torque_min=np.full(count, -2.0),
            torque_max=np.full(count, 2.0),
            kp=np.ones(count),
            kd=np.zeros(count),
        )
        tau = controller.command(
            plan,
            current_time=0.005,
            q_measured=np.zeros(count),
            v_measured=np.zeros(count),
        )
        np.testing.assert_allclose(tau, 0.5)

        newer = MPCPlan(**{**plan.__dict__, "measurement_time": 0.1, "available_time": 0.15})
        pending = deque((plan, newer))
        active = activate_available_plan(pending, 0.16, None)
        self.assertIs(active, newer)
        self.assertEqual(list(pending), [plan])


if __name__ == "__main__":
    unittest.main()
