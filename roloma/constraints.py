"""Paper-compatible bound and point-contact constraint helpers."""

from __future__ import annotations

import math

import numpy as np


def _unit_vector(vector: np.ndarray, *, name: str) -> np.ndarray:
    value = np.asarray(vector, dtype=float).reshape(3)
    norm = np.linalg.norm(value)
    if not np.isfinite(norm) or norm <= 0.0:
        raise ValueError(f"{name} must have a finite nonzero norm")
    return value / norm


def contact_basis(
    normal: np.ndarray,
    tangent: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return an orthonormal direct frame ``(tangent, bitangent, normal)``."""
    normal_unit = _unit_vector(normal, name="normal")
    if tangent is None:
        reference_axes = np.eye(3)
        reference = reference_axes[
            int(np.argmin(np.abs(reference_axes @ normal_unit)))
        ]
        tangent_unit = reference - normal_unit * np.dot(
            reference, normal_unit
        )
        tangent_unit = _unit_vector(tangent_unit, name="tangent")
    else:
        tangent_value = np.asarray(tangent, dtype=float).reshape(3)
        tangent_value = tangent_value - normal_unit * np.dot(
            tangent_value, normal_unit
        )
        tangent_unit = _unit_vector(tangent_value, name="tangent")
    bitangent_unit = _unit_vector(
        np.cross(normal_unit, tangent_unit), name="bitangent"
    )
    # cross(t, b) = n, so (t, b, n) is a direct frame.
    return tangent_unit, bitangent_unit, normal_unit


def friction_pyramid(
    friction_coefficient: float,
    *,
    normal: np.ndarray = np.array([0.0, 0.0, 1.0]),
    tangent: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Return ``A, b`` for the paper's four-sided inner friction pyramid.

    The five inequalities are ``A @ force <= b``. The first four implement
    Eqs. (9)–(10), and the last row is the closed numerical approximation
    ``force dot normal >= 0`` of Eq. (11).
    """
    mu = float(friction_coefficient)
    if not np.isfinite(mu) or mu <= 0.0:
        raise ValueError("friction_coefficient must be finite and positive")
    tangent_unit, bitangent_unit, normal_unit = contact_basis(
        normal, tangent
    )
    scale = mu / math.sqrt(2.0)
    matrix = np.vstack(
        (
            tangent_unit - scale * normal_unit,
            -tangent_unit - scale * normal_unit,
            bitangent_unit - scale * normal_unit,
            -bitangent_unit - scale * normal_unit,
            -normal_unit,
        )
    )
    return matrix, np.zeros(5)


def stack_friction_pyramids(
    friction_coefficients: np.ndarray,
    *,
    normals: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    coefficients = np.asarray(friction_coefficients, dtype=float).reshape(-1)
    count = coefficients.size
    if normals is None:
        normal_values = np.tile(np.array([0.0, 0.0, 1.0]), (count, 1))
    else:
        normal_values = np.asarray(normals, dtype=float)
        if normal_values.shape != (count, 3):
            raise ValueError(
                f"normals must have shape {(count, 3)}, got {normal_values.shape}"
            )

    matrix = np.zeros((5 * count, 3 * count))
    bound = np.zeros(5 * count)
    for index, (coefficient, normal) in enumerate(
        zip(coefficients, normal_values, strict=True)
    ):
        block, block_bound = friction_pyramid(
            coefficient, normal=normal
        )
        matrix[5 * index : 5 * (index + 1), 3 * index : 3 * (index + 1)] = block
        bound[5 * index : 5 * (index + 1)] = block_bound
    return matrix, bound


def friction_violation(
    force: np.ndarray, matrix: np.ndarray, bound: np.ndarray
) -> float:
    values = np.asarray(matrix) @ np.asarray(force).reshape(-1)
    violations = np.maximum(values - np.asarray(bound).reshape(-1), 0.0)
    return float(np.max(violations, initial=0.0))


def bounds_violation(
    values: np.ndarray, lower: np.ndarray, upper: np.ndarray
) -> float:
    values_array = np.asarray(values)
    lower_array = np.asarray(lower)
    upper_array = np.asarray(upper)
    lower_violation = np.maximum(lower_array - values_array, 0.0)
    upper_violation = np.maximum(values_array - upper_array, 0.0)
    return float(
        max(
            np.max(lower_violation, initial=0.0),
            np.max(upper_violation, initial=0.0),
        )
    )
