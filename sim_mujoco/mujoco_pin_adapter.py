from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

import mujoco
import numpy as np


def quat_wxyz_to_rotation(quat: np.ndarray) -> np.ndarray:
    """Rotation matrix for a MuJoCo quaternion ordered as wxyz."""

    w, x, y, z = quat / np.linalg.norm(quat)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w),     2 * (x*z + y*w)],
        [2 * (x*y + z*w),     1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w),     2 * (y*z + x*w),     1 - 2 * (x*x + y*y)],
    ])


@dataclass(frozen=True)
class JointMapping:
    name: str
    pin_q: int
    pin_v: int
    mj_q: int
    mj_v: int
    actuator: int
    gear: float
    sign: float
    offset: float


class MujocoPinocchioAdapter:
    """Convert states and torques between MuJoCo and Pinocchio conventions."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        pin_model,
        root_joint_name: str = "root_joint",
        joint_conventions: Mapping[str, tuple[float, float]] | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.pin_model = pin_model

        root_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, root_joint_name
        )
        assert root_id >= 0, f"MuJoCo joint '{root_joint_name}' was not found"
        assert model.jnt_type[root_id] == mujoco.mjtJoint.mjJNT_FREE
        assert (model.nq, model.nv) == (pin_model.nq, pin_model.nv)

        self.root_q = int(model.jnt_qposadr[root_id])
        self.root_v = int(model.jnt_dofadr[root_id])

        conventions = dict(joint_conventions or {})
        self.joints: list[JointMapping] = []

        for joint_id in range(2, pin_model.njoints):
            if pin_model.nvs[joint_id] != 1:
                continue

            name = str(pin_model.names[joint_id])
            mj_joint = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, name
            )
            actuator = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"motor_{name}"
            )
            assert mj_joint >= 0, f"MuJoCo joint '{name}' was not found"
            assert actuator >= 0, f"MuJoCo actuator 'motor_{name}' was not found"

            sign, offset = conventions.get(name, (1.0, 0.0))
            self.joints.append(
                JointMapping(
                    name=name,
                    pin_q=int(pin_model.idx_qs[joint_id]),
                    pin_v=int(pin_model.idx_vs[joint_id]),
                    mj_q=int(model.jnt_qposadr[mj_joint]),
                    mj_v=int(model.jnt_dofadr[mj_joint]),
                    actuator=actuator,
                    gear=float(model.actuator_gear[actuator, 0]),
                    sign=sign,
                    offset=offset,
                )
            )

        assert len(self.joints) == pin_model.nv - 6

    def torque_limits(self) -> tuple[np.ndarray, np.ndarray]:
        """Return MuJoCo actuator limits expressed as Pinocchio joint torques."""

        lower = []
        upper = []
        for joint in self.joints:
            ctrl = self.model.actuator_ctrlrange[joint.actuator]
            force = self.model.actuator_forcerange[joint.actuator]
            actuator_range = np.array([
                max(ctrl[0], force[0]),
                min(ctrl[1], force[1]),
            ])
            torque_range = np.sort(joint.sign * joint.gear * actuator_range)
            lower.append(torque_range[0])
            upper.append(torque_range[1])

        return np.asarray(lower), np.asarray(upper)

    def get_pinocchio_state(self) -> tuple[np.ndarray, np.ndarray]:
        q = np.zeros(self.pin_model.nq)
        v = np.zeros(self.pin_model.nv)

        q_mj = self.data.qpos
        v_mj = self.data.qvel

        # MuJoCo free joint: position + quaternion wxyz.
        q[:3] = q_mj[self.root_q:self.root_q + 3]
        qw, qx, qy, qz = q_mj[self.root_q + 3:self.root_q + 7]
        q[3:7] = [qx, qy, qz, qw]  # Pinocchio uses xyzw.

        # MuJoCo free-joint linear velocity is expressed in the world frame;
        # Pinocchio uses the base-local tangent velocity.
        rotation_world_base = quat_wxyz_to_rotation(
            q_mj[self.root_q + 3:self.root_q + 7]
        )
        v[:3] = rotation_world_base.T @ v_mj[self.root_v:self.root_v + 3]
        v[3:6] = v_mj[self.root_v + 3:self.root_v + 6]

        for joint in self.joints:
            q[joint.pin_q] = joint.sign * q_mj[joint.mj_q] + joint.offset
            v[joint.pin_v] = joint.sign * v_mj[joint.mj_v]

        return q, v

    def set_pinocchio_state(
        self,
        q: np.ndarray,
        v: np.ndarray | None = None,
    ) -> None:
        q_mj = self.data.qpos
        v_mj = self.data.qvel

        q_mj[self.root_q:self.root_q + 3] = q[:3]
        qx, qy, qz, qw = q[3:7]
        quat_wxyz = np.array([qw, qx, qy, qz])
        quat_wxyz /= np.linalg.norm(quat_wxyz)
        q_mj[self.root_q + 3:self.root_q + 7] = quat_wxyz

        for joint in self.joints:
            q_mj[joint.mj_q] = (q[joint.pin_q] - joint.offset) / joint.sign

        if v is not None:
            rotation_world_base = quat_wxyz_to_rotation(quat_wxyz)
            v_mj[self.root_v:self.root_v + 3] = rotation_world_base @ v[:3]
            v_mj[self.root_v + 3:self.root_v + 6] = v[3:6]

            for joint in self.joints:
                v_mj[joint.mj_v] = joint.sign * v[joint.pin_v]

        mujoco.mj_forward(self.model, self.data)

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray]:
        q = np.array([
            joint.sign * self.data.qpos[joint.mj_q] + joint.offset
            for joint in self.joints
        ])
        v = np.array([
            joint.sign * self.data.qvel[joint.mj_v]
            for joint in self.joints
        ])
        return q, v

    def set_joint_torques(self, tau: np.ndarray) -> None:
        self.data.ctrl[:] = 0.0
        for value, joint in zip(tau, self.joints):
            self.data.ctrl[joint.actuator] = joint.sign * value / joint.gear
