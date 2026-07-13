"""Versioned JSON task loader for RoLoMa NLP Problem 1."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from roloma.model import RoLoMaModel
from roloma.transcription import (
    Problem1AcceptanceThresholds,
    Problem1Options,
    Problem1Regularization,
)
from tasks.spec import ContactSchedule, EndEffectorPoseTarget, TaskSpec


def load_problem1_config(
    path: Path, model: RoLoMaModel
) -> tuple[TaskSpec, Problem1Options, dict[str, Any]]:
    config = json.loads(path.read_text())
    if config.get("schema_version") not in {1, 2}:
        raise ValueError("Unsupported Problem 1 task schema")
    if config.get("reference_configuration") != "standing_with_arm_up":
        raise ValueError("Phase 2 configs require standing_with_arm_up")

    duration = float(config["duration"])
    segments = int(config["segments"])
    foot_positions = model.foot_positions_numeric(model.q0)
    contacts = ContactSchedule.full_stance(segments, foot_positions)
    targets = []
    for item in config.get("end_effector_targets", []):
        targets.append(
            EndEffectorPoseTarget(
                knot=int(item["knot"]),
                position=np.asarray(item["position"], dtype=float),
                rotation=(
                    np.asarray(item["rotation"], dtype=float)
                    if item.get("rotation") is not None
                    else None
                ),
            )
        )
    task = TaskSpec(
        name=str(config["name"]),
        duration=duration,
        segments=segments,
        q_initial=model.q0,
        contacts=contacts,
        friction_coefficients=np.asarray(
            config["friction_coefficients"], dtype=float
        ),
        end_effector_targets=tuple(targets),
        fixed_base=bool(config.get("fixed_base", False)),
        seed=int(config.get("seed", 0)),
    )
    solver = config.get("solver", {})
    if solver.get("name", "ipopt") != "ipopt":
        raise ValueError("Phase 2 task configs require the Ipopt solver")
    objective = config.get("objective", {})
    acceptance = config.get("acceptance_thresholds", {})
    options = Problem1Options(
        max_iterations=int(solver.get("max_iterations", 1000)),
        tolerance=float(solver.get("tolerance", 1e-8)),
        acceptable_tolerance=float(
            solver.get("acceptable_tolerance", 1e-6)
        ),
        print_level=int(solver.get("print_level", 0)),
        expand=bool(solver.get("expand", True)),
        base_velocity_limit=tuple(
            float(value) for value in config["base_velocity_limit"]
        ),
        regularization=Problem1Regularization(
            torque_weight=float(objective.get("torque_weight", 1.0)),
            contact_force_weight=float(
                objective.get("contact_force_weight", 1.0)
            ),
        ),
        acceptance=Problem1AcceptanceThresholds(
            equality=float(acceptance.get("equality", 1e-6)),
            inequality=float(acceptance.get("inequality", 1e-6)),
            stance_position=float(
                acceptance.get("stance_position", 1e-5)
            ),
            end_effector_position=float(
                acceptance.get("end_effector_position", 1e-4)
            ),
            end_effector_orientation=float(
                acceptance.get("end_effector_orientation", 1e-3)
            ),
            boundary_velocity=float(
                acceptance.get("boundary_velocity", 1e-6)
            ),
        ),
    )
    return task, options, config


__all__ = ["load_problem1_config"]
