# sim_mujoco/mujoco_pin_adapter.py

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np


def quat_wxyz_to_rotation(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)

    w, x, y, z = q

    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w),     2 * (x*z + y*w)],
        [2 * (x*y + z*w),     1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w),     2 * (y*z + x*w),     1 - 2 * (x*x + y*y)],
    ])


@dataclass(frozen=True)
class JointMapping:
    name: str
    qpos_adr: int
    qvel_adr: int
    actuator_id: int
    sign: float = 1.0
    offset: float = 0.0


class MujocoPinocchioAdapter:
    def __init__(
        self,
        mj_model: mujoco.MjModel,
        mj_data: mujoco.MjData,
        pin_model,
        root_joint_name: str = "root_joint",
    ) -> None:
        self.m = mj_model
        self.d = mj_data
        self.pin_model = pin_model

        root_id = mujoco.mj_name2id(
            self.m,
            mujoco.mjtObj.mjOBJ_JOINT,
            root_joint_name,
        )
        if root_id < 0:
            raise ValueError(f"MuJoCo root joint not found: {root_joint_name}")

        self.root_qpos_adr = int(self.m.jnt_qposadr[root_id])
        self.root_qvel_adr = int(self.m.jnt_dofadr[root_id])

        pin_joint_names = [
            str(self.pin_model.names[joint_id])
            for joint_id in range(1, self.pin_model.njoints)
            if self.pin_model.nvs[joint_id] == 1
        ]

        self.joints: list[JointMapping] = []

        for name in pin_joint_names:
            mj_joint_id = mujoco.mj_name2id(
                self.m,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )
            if mj_joint_id < 0:
                raise ValueError(f"MuJoCo joint not found: {name}")

            actuator_name = f"motor_{name}"
            actuator_id = mujoco.mj_name2id(
                self.m,
                mujoco.mjtObj.mjOBJ_ACTUATOR,
                actuator_name,
            )
            if actuator_id < 0:
                raise ValueError(
                    f"MuJoCo actuator not found: {actuator_name}"
                )

            self.joints.append(
                JointMapping(
                    name=name,
                    qpos_adr=int(self.m.jnt_qposadr[mj_joint_id]),
                    qvel_adr=int(self.m.jnt_dofadr[mj_joint_id]),
                    actuator_id=actuator_id,
                )
            )

        expected_nj = self.pin_model.nv - 6
        if len(self.joints) != expected_nj:
            raise ValueError(
                f"Joint count mismatch: MuJoCo adapter={len(self.joints)}, "
                f"Pinocchio={expected_nj}"
            )

    def get_pinocchio_state(self) -> tuple[np.ndarray, np.ndarray]:
        q_pin = np.zeros(self.pin_model.nq)
        v_pin = np.zeros(self.pin_model.nv)

        qa = self.root_qpos_adr
        va = self.root_qvel_adr

        base_pos_world = self.d.qpos[qa:qa + 3].copy()
        quat_mj_wxyz = self.d.qpos[qa + 3:qa + 7].copy()

        # MuJoCo wxyz -> Pinocchio xyzw
        qw, qx, qy, qz = quat_mj_wxyz

        q_pin[:3] = base_pos_world
        q_pin[3:7] = [qx, qy, qz, qw]

        rotation_world_base = quat_wxyz_to_rotation(quat_mj_wxyz)

        linear_velocity_world = self.d.qvel[va:va + 3].copy()
        angular_velocity_local = self.d.qvel[va + 3:va + 6].copy()

        # Pinocchio free-flyer tangent velocity
        v_pin[:3] = rotation_world_base.T @ linear_velocity_world
        v_pin[3:6] = angular_velocity_local

        for index, mapping in enumerate(self.joints):
            q_mj = float(self.d.qpos[mapping.qpos_adr])
            v_mj = float(self.d.qvel[mapping.qvel_adr])

            q_pin[7 + index] = (
                mapping.sign * q_mj + mapping.offset
            )
            v_pin[6 + index] = mapping.sign * v_mj

        return q_pin, v_pin

    def set_pinocchio_state(
        self,
        q_pin: np.ndarray,
        v_pin: np.ndarray | None = None,
    ) -> None:
        q_pin = np.asarray(q_pin, dtype=float)

        if q_pin.shape != (self.pin_model.nq,):
            raise ValueError("Incorrect Pinocchio q dimension")

        qa = self.root_qpos_adr
        va = self.root_qvel_adr

        self.d.qpos[qa:qa + 3] = q_pin[:3]

        qx, qy, qz, qw = q_pin[3:7]
        quat_mj_wxyz = np.array([qw, qx, qy, qz], dtype=float)
        quat_mj_wxyz /= np.linalg.norm(quat_mj_wxyz)

        self.d.qpos[qa + 3:qa + 7] = quat_mj_wxyz

        for index, mapping in enumerate(self.joints):
            q_value = (
                q_pin[7 + index] - mapping.offset
            ) / mapping.sign
            self.d.qpos[mapping.qpos_adr] = q_value

        if v_pin is not None:
            v_pin = np.asarray(v_pin, dtype=float)

            rotation_world_base = quat_wxyz_to_rotation(
                quat_mj_wxyz
            )

            self.d.qvel[va:va + 3] = (
                rotation_world_base @ v_pin[:3]
            )
            self.d.qvel[va + 3:va + 6] = v_pin[3:6]

            for index, mapping in enumerate(self.joints):
                self.d.qvel[mapping.qvel_adr] = (
                    mapping.sign * v_pin[6 + index]
                )

        mujoco.mj_forward(self.m, self.d)

    def get_joint_state(self) -> tuple[np.ndarray, np.ndarray]:
        qj = np.zeros(len(self.joints))
        vj = np.zeros(len(self.joints))

        for index, mapping in enumerate(self.joints):
            qj[index] = (
                mapping.sign * self.d.qpos[mapping.qpos_adr]
                + mapping.offset
            )
            vj[index] = (
                mapping.sign * self.d.qvel[mapping.qvel_adr]
            )

        return qj, vj

    def set_joint_torques(self, tau_pin: np.ndarray) -> None:
        tau_pin = np.asarray(tau_pin, dtype=float)

        if tau_pin.shape != (len(self.joints),):
            raise ValueError(
                f"Expected {len(self.joints)} torques, "
                f"got {tau_pin.shape}"
            )

        self.d.ctrl[:] = 0.0

        for tau, mapping in zip(tau_pin, self.joints):
            # q_pin = sign * q_mj + offset
            # virtual work requires tau_mj = sign * tau_pin
            self.d.ctrl[mapping.actuator_id] = (
                mapping.sign * tau
            )
