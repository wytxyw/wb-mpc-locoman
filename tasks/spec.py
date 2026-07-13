"""Immutable task types shared by RoLoMa Problems 1–3."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def _readonly_array(value, *, dtype=None) -> np.ndarray:
    array = np.array(value, dtype=dtype, copy=True)
    array.setflags(write=False)
    return array


@dataclass(frozen=True)
class ContactSchedule:
    """Control-knot contact flags and corresponding stance positions."""

    active: np.ndarray
    foot_targets: np.ndarray

    def __post_init__(self):
        active = _readonly_array(self.active, dtype=bool)
        targets = _readonly_array(self.foot_targets, dtype=float)
        if active.ndim != 2 or active.shape[1] != 4:
            raise ValueError(
                f"active must have shape (segments, 4), got {active.shape}"
            )
        expected_targets = (active.shape[0], 4, 3)
        if targets.shape != expected_targets:
            raise ValueError(
                f"foot_targets must have shape {expected_targets}, got {targets.shape}"
            )
        if np.any(active & ~np.all(np.isfinite(targets), axis=2)):
            raise ValueError("Every active contact requires a finite foot target")
        object.__setattr__(self, "active", active)
        object.__setattr__(self, "foot_targets", targets)

    @property
    def segments(self) -> int:
        return int(self.active.shape[0])

    @classmethod
    def full_stance(
        cls, segments: int, foot_positions: np.ndarray
    ) -> "ContactSchedule":
        if segments <= 0:
            raise ValueError("segments must be positive")
        positions = np.asarray(foot_positions, dtype=float)
        if positions.shape != (4, 3):
            raise ValueError(
                f"foot_positions must have shape (4, 3), got {positions.shape}"
            )
        return cls(
            active=np.ones((segments, 4), dtype=bool),
            foot_targets=np.broadcast_to(positions, (segments, 4, 3)),
        )


@dataclass(frozen=True)
class EndEffectorPoseTarget:
    knot: int
    position: np.ndarray
    rotation: np.ndarray | None = None

    def __post_init__(self):
        if self.knot < 0:
            raise ValueError("knot must be nonnegative")
        position = _readonly_array(self.position, dtype=float).reshape(3)
        if not np.all(np.isfinite(position)):
            raise ValueError("position must be finite")
        object.__setattr__(self, "position", position)
        if self.rotation is not None:
            rotation = _readonly_array(self.rotation, dtype=float)
            if rotation.shape != (3, 3):
                raise ValueError("rotation must have shape (3, 3)")
            if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-10):
                raise ValueError("rotation must be orthonormal")
            if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-10):
                raise ValueError("rotation must have determinant +1")
            object.__setattr__(self, "rotation", rotation)


@dataclass(frozen=True)
class TaskSpec:
    name: str
    duration: float
    segments: int
    q_initial: np.ndarray
    contacts: ContactSchedule
    friction_coefficients: np.ndarray
    end_effector_targets: tuple[EndEffectorPoseTarget, ...] = field(
        default_factory=tuple
    )
    fixed_base: bool = False
    seed: int = 0

    def __post_init__(self):
        if not self.name:
            raise ValueError("name must be nonempty")
        if not np.isfinite(self.duration) or self.duration <= 0.0:
            raise ValueError("duration must be finite and positive")
        if self.segments <= 0:
            raise ValueError("segments must be positive")
        if self.contacts.segments != self.segments:
            raise ValueError("contact schedule length must equal segments")
        if not isinstance(self.fixed_base, bool):
            raise ValueError("fixed_base must be boolean")
        q_initial = _readonly_array(self.q_initial, dtype=float).reshape(-1)
        if not np.all(np.isfinite(q_initial)):
            raise ValueError("q_initial must be finite")
        friction = _readonly_array(
            self.friction_coefficients, dtype=float
        ).reshape(-1)
        if friction.shape != (4,) or np.any(~np.isfinite(friction)) or np.any(
            friction <= 0.0
        ):
            raise ValueError(
                "friction_coefficients must contain four finite positive values"
            )
        targets = tuple(self.end_effector_targets)
        if any(target.knot > self.segments for target in targets):
            raise ValueError("end-effector target knot exceeds final state knot")
        object.__setattr__(self, "q_initial", q_initial)
        object.__setattr__(self, "friction_coefficients", friction)
        object.__setattr__(self, "end_effector_targets", targets)

    @property
    def step(self) -> float:
        return self.duration / self.segments

    @property
    def knots(self) -> int:
        return self.segments + 1

    @property
    def time(self) -> np.ndarray:
        return np.linspace(0.0, self.duration, self.knots)
