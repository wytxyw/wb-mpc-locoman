# sim_mujoco/mujoco_pin_adapter.py

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

import mujoco
import numpy as np


def quat_wxyz_to_rotation(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError("Quaternion must contain four finite values")
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError("Quaternion norm is zero")
    q = q / norm

    w, x, y, z = q

    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w),     2 * (x*z + y*w)],
        [2 * (x*y + z*w),     1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w),     2 * (y*z + x*w),     1 - 2 * (x*x + y*y)],
    ])


@dataclass(frozen=True)
class JointMapping:
    name: str
    pin_qpos_adr: int
    pin_qvel_adr: int
    qpos_adr: int
    qvel_adr: int
    actuator_id: int
    actuator_gear: float
    sign: float = 1.0
    offset: float = 0.0


class MujocoPinocchioAdapter:
    def __init__(
        self,
        mj_model: mujoco.MjModel,
        mj_data: mujoco.MjData,
        pin_model,
        root_joint_name: str = "root_joint",
        joint_conventions: Mapping[str, tuple[float, float]] | None = None,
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
        if self.m.jnt_type[root_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"MuJoCo root joint is not free: {root_joint_name}")
        if (
            self.pin_model.njoints < 2
            or self.pin_model.nqs[1] != 7
            or self.pin_model.nvs[1] != 6
        ):
            raise ValueError("Pinocchio model has no floating base")
        if self.m.nq != self.pin_model.nq or self.m.nv != self.pin_model.nv:
            raise ValueError(
                f"Model dimension mismatch: MuJoCo nq/nv={self.m.nq}/{self.m.nv}, "
                f"Pinocchio={self.pin_model.nq}/{self.pin_model.nv}"
            )

        self.root_qpos_adr = int(self.m.jnt_qposadr[root_id])
        self.root_qvel_adr = int(self.m.jnt_dofadr[root_id])

        pin_joints = [
            (
                str(self.pin_model.names[joint_id]),
                int(self.pin_model.idx_qs[joint_id]),
                int(self.pin_model.idx_vs[joint_id]),
            )
            for joint_id in range(1, self.pin_model.njoints)
            if self.pin_model.nvs[joint_id] == 1
        ]
        conventions = dict(joint_conventions or {})
        unknown = set(conventions) - {name for name, _, _ in pin_joints}
        if unknown:
            raise ValueError(f"Joint conventions contain unknown joints: {sorted(unknown)}")

        self.joints: list[JointMapping] = []

        for name, pin_qpos_adr, pin_qvel_adr in pin_joints:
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
            if int(self.m.actuator_trnid[actuator_id, 0]) != mj_joint_id:
                raise ValueError(f"Actuator {actuator_name} does not drive {name}")
            if not self.m.actuator_ctrllimited[actuator_id]:
                raise ValueError(f"Actuator {actuator_name} has no control limits")
            if not self.m.actuator_forcelimited[actuator_id]:
                raise ValueError(f"Actuator {actuator_name} has no force limits")
            gear = float(self.m.actuator_gear[actuator_id, 0])
            if not np.isfinite(gear) or abs(gear) < 1e-12:
                raise ValueError(f"Actuator {actuator_name} has invalid gear {gear}")
            sign, offset = conventions.get(name, (1.0, 0.0))
            if sign not in (-1.0, 1.0) or not np.isfinite(offset):
                raise ValueError(f"Invalid sign/offset convention for {name}")

            self.joints.append(
                JointMapping(
                    name=name,
                    pin_qpos_adr=pin_qpos_adr,
                    pin_qvel_adr=pin_qvel_adr,
                    qpos_adr=int(self.m.jnt_qposadr[mj_joint_id]),
                    qvel_adr=int(self.m.jnt_dofadr[mj_joint_id]),
                    actuator_id=actuator_id,
                    actuator_gear=gear,
                    sign=sign,
                    offset=offset,
                )
            )

        expected_nj = self.pin_model.nv - 6
        if len(self.joints) != expected_nj:
            raise ValueError(
                f"Joint count mismatch: MuJoCo adapter={len(self.joints)}, "
                f"Pinocchio={expected_nj}"
            )
        if self.m.nu != len(self.joints):
            raise ValueError(
                f"Expected one actuator per controlled joint, got {self.m.nu}"
            )

    def torque_limits(self) -> tuple[np.ndarray, np.ndarray]:
        """Return actuator control limits as Pinocchio joint torques."""
        lower = np.empty(len(self.joints))
        upper = np.empty(len(self.joints))
        for index, mapping in enumerate(self.joints):
            control_range = self.m.actuator_ctrlrange[mapping.actuator_id]
            force_range = self.m.actuator_forcerange[mapping.actuator_id]
            control_range = np.array([
                max(control_range[0], force_range[0]),
                min(control_range[1], force_range[1]),
            ])
            if control_range[0] > control_range[1]:
                raise ValueError(f"Actuator {mapping.name} has incompatible limits")
            endpoints = mapping.sign * mapping.actuator_gear * control_range
            lower[index], upper[index] = np.sort(endpoints)
        return lower, upper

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

        for mapping in self.joints:
            q_mj = float(self.d.qpos[mapping.qpos_adr])
            v_mj = float(self.d.qvel[mapping.qvel_adr])

            q_pin[mapping.pin_qpos_adr] = (
                mapping.sign * q_mj + mapping.offset
            )
            v_pin[mapping.pin_qvel_adr] = mapping.sign * v_mj

        if not np.all(np.isfinite(q_pin)) or not np.all(np.isfinite(v_pin)):
            raise FloatingPointError("MuJoCo state contains NaN or Inf")

        return q_pin, v_pin

    def set_pinocchio_state(
        self,
        q_pin: np.ndarray,
        v_pin: np.ndarray | None = None,
    ) -> None:
        q_pin = np.asarray(q_pin, dtype=float)

        if q_pin.shape != (self.pin_model.nq,) or not np.all(np.isfinite(q_pin)):
            raise ValueError("Pinocchio q has an invalid dimension or non-finite value")

        qa = self.root_qpos_adr
        va = self.root_qvel_adr

        self.d.qpos[qa:qa + 3] = q_pin[:3]

        qx, qy, qz, qw = q_pin[3:7]
        quat_mj_wxyz = np.array([qw, qx, qy, qz], dtype=float)
        quat_norm = np.linalg.norm(quat_mj_wxyz)
        if quat_norm < 1e-12:
            raise ValueError("Pinocchio base quaternion norm is zero")
        quat_mj_wxyz /= quat_norm

        self.d.qpos[qa + 3:qa + 7] = quat_mj_wxyz

        for mapping in self.joints:
            q_value = (
                q_pin[mapping.pin_qpos_adr] - mapping.offset
            ) / mapping.sign
            self.d.qpos[mapping.qpos_adr] = q_value

        if v_pin is not None:
            v_pin = np.asarray(v_pin, dtype=float)
            if v_pin.shape != (self.pin_model.nv,) or not np.all(np.isfinite(v_pin)):
                raise ValueError("Pinocchio v has an invalid dimension or non-finite value")

            rotation_world_base = quat_wxyz_to_rotation(
                quat_mj_wxyz
            )

            self.d.qvel[va:va + 3] = (
                rotation_world_base @ v_pin[:3]
            )
            self.d.qvel[va + 3:va + 6] = v_pin[3:6]

            for mapping in self.joints:
                self.d.qvel[mapping.qvel_adr] = (
                    mapping.sign * v_pin[mapping.pin_qvel_adr]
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

        if not np.all(np.isfinite(qj)) or not np.all(np.isfinite(vj)):
            raise FloatingPointError("MuJoCo joint state contains NaN or Inf")

        return qj, vj

    def set_joint_torques(self, tau_pin: np.ndarray) -> None:
        tau_pin = np.asarray(tau_pin, dtype=float)

        if tau_pin.shape != (len(self.joints),):
            raise ValueError(
                f"Expected {len(self.joints)} torques, "
                f"got {tau_pin.shape}"
            )
        if not np.all(np.isfinite(tau_pin)):
            raise ValueError("Joint torques contain NaN or Inf")

        self.d.ctrl[:] = 0.0

        for tau, mapping in zip(tau_pin, self.joints):
            # q_pin = sign * q_mj + offset
            # virtual work requires tau_mj = sign * tau_pin
            self.d.ctrl[mapping.actuator_id] = (
                mapping.sign * tau / mapping.actuator_gear
            )
