"""Six-axis B2 + Z1 model adapter for the RoLoMa reproduction.

The paper uses modified Rodrigues parameters. This adapter deliberately keeps
Pinocchio's quaternion free flyer and exposes configuration-manifold
``integrate``/``difference`` operations with a 24-dimensional tangent space.
"""

from __future__ import annotations

from dataclasses import dataclass

import casadi as ca
import numpy as np
import pinocchio as pin
import pinocchio.casadi as cpin

from dynamics import DynamicsWholeBodyTorque
from utils.robot import B2_Z1


@dataclass(frozen=True)
class ModelDimensions:
    nq: int
    nv: int
    nj: int
    foot_force_dim: int
    disturbance_dim: int = 3


class RoLoMaModel:
    """Repository-native model with paper-oriented force/Jacobian functions."""

    foot_names = ("FR_foot", "FL_foot", "RR_foot", "RL_foot")
    end_effector_name = "gripperCenter"

    def __init__(self, reference_pose: str = "standing_with_arm_up"):
        self.robot = B2_Z1(reference_pose=reference_pose, arm_joints=6)
        self.robot.set_gait_sequence("stand", 1.0)
        self.model = self.robot.model
        self.data = self.robot.data
        self.q0 = np.asarray(self.robot.q0).copy()
        self.foot_frame_ids = tuple(self.robot.foot_frames)
        self.end_effector_frame_id = int(self.robot.arm_ee_frame)
        self.dimensions = ModelDimensions(
            nq=self.robot.nq,
            nv=self.robot.nv,
            nj=self.robot.nj,
            foot_force_dim=3 * len(self.foot_frame_ids),
        )
        self.mass = float(pin.computeTotalMass(self.model, self.data))

        self.joint_position_lower = np.asarray(
            self.robot.joint_pos_min
        ).copy()
        self.joint_position_upper = np.asarray(
            self.robot.joint_pos_max
        ).copy()
        self.joint_velocity_limit = np.asarray(
            self.robot.joint_vel_max
        ).copy()
        self.joint_torque_limit = np.asarray(
            self.robot.joint_torque_max
        ).copy()
        self.selection_matrix = np.hstack(
            (np.zeros((self.robot.nj, 6)), np.eye(self.robot.nj))
        )

        self._casadi_model = cpin.Model(self.model)
        self._casadi_data = self._casadi_model.createData()
        frames = list(self.foot_frame_ids) + [self.end_effector_frame_id]
        self._baseline_dynamics = DynamicsWholeBodyTorque(
            self.model, self.mass, frames
        )
        self._build_functions()
        self._validate_model_contract()

    @property
    def nq(self) -> int:
        return self.dimensions.nq

    @property
    def nv(self) -> int:
        return self.dimensions.nv

    @property
    def nj(self) -> int:
        return self.dimensions.nj

    @property
    def foot_force_dim(self) -> int:
        return self.dimensions.foot_force_dim

    def _validate_model_contract(self) -> None:
        expected = (25, 24, 18, 12)
        actual = (self.nq, self.nv, self.nj, self.foot_force_dim)
        if actual != expected:
            raise ValueError(
                f"Unexpected six-axis B2+Z1 dimensions: {actual}, expected {expected}"
            )
        actual_feet = tuple(
            self.model.frames[index].name for index in self.foot_frame_ids
        )
        if actual_feet != self.foot_names:
            raise ValueError(
                f"Unexpected foot frames: {actual_feet}, expected {self.foot_names}"
            )
        actual_ee = self.model.frames[self.end_effector_frame_id].name
        if actual_ee != self.end_effector_name:
            raise ValueError(
                f"Unexpected end-effector frame: {actual_ee}"
            )
        if self.selection_matrix.shape != (self.nj, self.nv):
            raise ValueError("Invalid actuation selection matrix")

    def _build_functions(self) -> None:
        q = ca.SX.sym("q", self.nq)
        q_other = ca.SX.sym("q_other", self.nq)
        tangent = ca.SX.sym("tangent", self.nv)
        velocity = ca.SX.sym("velocity", self.nv)
        acceleration = ca.SX.sym("acceleration", self.nv)
        foot_forces = ca.SX.sym("foot_forces", self.foot_force_dim)
        disturbance = ca.SX.sym("disturbance", 3)
        target_rotation = ca.SX.sym("target_rotation", 3, 3)

        q_integrated = cpin.integrate(self._casadi_model, q, tangent)
        q_difference = cpin.difference(
            self._casadi_model, q, q_other
        )
        self.integrate = ca.Function(
            "roloma_integrate", [q, tangent], [q_integrated]
        )
        self.difference = ca.Function(
            "roloma_difference", [q, q_other], [q_difference]
        )

        mass_matrix = cpin.crba(
            self._casadi_model, self._casadi_data, q
        )
        nonlinear_effects = cpin.nonLinearEffects(
            self._casadi_model, self._casadi_data, q, velocity
        )
        self.mass_matrix = ca.Function(
            "roloma_mass_matrix", [q], [mass_matrix]
        )
        self.nonlinear_effects = ca.Function(
            "roloma_nonlinear_effects",
            [q, velocity],
            [nonlinear_effects],
        )

        support_jacobians = []
        for frame_id in self.foot_frame_ids:
            jacobian = cpin.computeFrameJacobian(
                self._casadi_model,
                self._casadi_data,
                q,
                frame_id,
                pin.LOCAL_WORLD_ALIGNED,
            )
            support_jacobians.append(jacobian[:3, :])
        support_jacobian = ca.vertcat(*support_jacobians)
        ee_jacobian = cpin.computeFrameJacobian(
            self._casadi_model,
            self._casadi_data,
            q,
            self.end_effector_frame_id,
            pin.LOCAL_WORLD_ALIGNED,
        )[:3, :]
        self.support_jacobian = ca.Function(
            "roloma_support_jacobian", [q], [support_jacobian]
        )
        self.end_effector_jacobian = ca.Function(
            "roloma_end_effector_jacobian", [q], [ee_jacobian]
        )

        cpin.framesForwardKinematics(
            self._casadi_model, self._casadi_data, q
        )
        foot_positions = ca.horzcat(
            *[
                self._casadi_data.oMf[frame_id].translation
                for frame_id in self.foot_frame_ids
            ]
        ).T
        ee_placement = self._casadi_data.oMf[
            self.end_effector_frame_id
        ]
        self.foot_positions = ca.Function(
            "roloma_foot_positions", [q], [foot_positions]
        )
        self.end_effector_position = ca.Function(
            "roloma_end_effector_position",
            [q],
            [ee_placement.translation],
        )
        self.end_effector_rotation = ca.Function(
            "roloma_end_effector_rotation",
            [q],
            [ee_placement.rotation],
        )
        self.end_effector_orientation_error = ca.Function(
            "roloma_end_effector_orientation_error",
            [q, target_rotation],
            [cpin.log3(target_rotation.T @ ee_placement.rotation)],
        )

        baseline_rnea = self._baseline_dynamics.rnea_dynamics()
        all_forces = ca.vertcat(foot_forces, disturbance)
        generalized_effort = baseline_rnea(
            q, velocity, acceleration, all_forces
        )
        self.inverse_dynamics = ca.Function(
            "roloma_inverse_dynamics",
            [q, velocity, acceleration, foot_forces],
            [baseline_rnea(
                q,
                velocity,
                acceleration,
                ca.vertcat(foot_forces, ca.SX.zeros(3)),
            )],
        )
        self.inverse_dynamics_with_disturbance = ca.Function(
            "roloma_inverse_dynamics_with_disturbance",
            [q, velocity, acceleration, foot_forces, disturbance],
            [generalized_effort],
        )

    def integrate_numeric(
        self, configuration: np.ndarray, tangent: np.ndarray
    ) -> np.ndarray:
        return np.asarray(self.integrate(configuration, tangent)).reshape(-1)

    def difference_numeric(
        self, configuration_0: np.ndarray, configuration_1: np.ndarray
    ) -> np.ndarray:
        return np.asarray(
            self.difference(configuration_0, configuration_1)
        ).reshape(-1)

    def support_jacobian_numeric(
        self, configuration: np.ndarray
    ) -> np.ndarray:
        return np.asarray(self.support_jacobian(configuration))

    def end_effector_jacobian_numeric(
        self, configuration: np.ndarray
    ) -> np.ndarray:
        return np.asarray(self.end_effector_jacobian(configuration))

    def foot_positions_numeric(
        self, configuration: np.ndarray
    ) -> np.ndarray:
        return np.asarray(self.foot_positions(configuration))
