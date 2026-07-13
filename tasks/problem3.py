"""Versioned configuration loader for joint NLP Problem 3."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from robustness.suf_problem2 import Problem2AcceptanceThresholds
from roloma.problem3 import (
    Problem3AcceptanceThresholds,
    Problem3ObjectiveWeights,
    Problem3Options,
)


def load_problem3_config(
    path: Path,
) -> tuple[Path, Problem3Options, dict[str, Any]]:
    config = json.loads(path.read_text())
    if config.get("schema_version") != 1:
        raise ValueError("Unsupported Problem 3 configuration schema")
    task_config = Path(config["problem1_task_config"])
    objective = config["objective"]
    solver = config.get("solver", {})
    if solver.get("name", "ipopt") != "ipopt":
        raise ValueError("Phase 4 configs require the Ipopt solver")
    acceptance = config.get("acceptance_thresholds", {})
    suf_acceptance = acceptance.get("suf", {})
    comparison = acceptance.get("comparison", {})
    options = Problem3Options(
        max_iterations=int(solver.get("max_iterations", 2000)),
        tolerance=float(solver.get("tolerance", 1e-8)),
        acceptable_tolerance=float(
            solver.get("acceptable_tolerance", 1e-6)
        ),
        print_level=int(solver.get("print_level", 0)),
        expand=bool(solver.get("expand", True)),
        objective=Problem3ObjectiveWeights(
            suf_weight=float(objective["suf_weight"]),
            torque_regularization_weight=float(
                objective["torque_regularization_weight"]
            ),
            contact_force_regularization_weight=float(
                objective["contact_force_regularization_weight"]
            ),
        ),
        suf_acceptance=Problem2AcceptanceThresholds(
            equality=float(suf_acceptance.get("equality", 1e-6)),
            inequality=float(suf_acceptance.get("inequality", 1e-6)),
            rho_nonnegative=float(
                suf_acceptance.get("rho_nonnegative", 1e-9)
            ),
        ),
        comparison=Problem3AcceptanceThresholds(
            joint_independent_rho=float(
                comparison.get("joint_independent_rho", 1e-4)
            ),
            nonworse_sum_rho=float(
                comparison.get("nonworse_sum_rho", 1e-4)
            ),
            improvement_fraction=float(
                comparison.get("improvement_fraction", 0.01)
            ),
            deterministic_repeat=float(
                comparison.get("deterministic_repeat", 1e-6)
            ),
        ),
    )
    return task_config, options, config


__all__ = ["load_problem3_config"]
