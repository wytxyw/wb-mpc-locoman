"""Versioned configuration loader for fixed-trajectory NLP Problem 2."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from robustness.suf_problem2 import (
    Problem2AcceptanceThresholds,
    Problem2Options,
)


def load_problem2_config(
    path: Path,
) -> tuple[Path, Problem2Options, dict[str, Any]]:
    config = json.loads(path.read_text())
    if config.get("schema_version") != 1:
        raise ValueError("Unsupported Problem 2 configuration schema")
    input_dir = Path(config["input_trajectory_dir"])
    solver = config.get("solver", {})
    if solver.get("name", "ipopt") != "ipopt":
        raise ValueError("Phase 3 configs require the Ipopt solver")
    capability = config.get("capability", {})
    acceptance = config.get("acceptance_thresholds", {})
    options = Problem2Options(
        solver="ipopt",
        solve_mode=str(solver.get("solve_mode", "monolithic")),
        max_iterations=int(solver.get("max_iterations", 1000)),
        tolerance=float(solver.get("tolerance", 1e-9)),
        acceptable_tolerance=float(
            solver.get("acceptable_tolerance", 1e-7)
        ),
        print_level=int(solver.get("print_level", 0)),
        expand=bool(solver.get("expand", True)),
        friction_coefficient_scale=float(
            capability.get("friction_coefficient_scale", 1.0)
        ),
        torque_limit_scale=float(capability.get("torque_limit_scale", 1.0)),
        acceptance=Problem2AcceptanceThresholds(
            equality=float(acceptance.get("equality", 1e-6)),
            inequality=float(acceptance.get("inequality", 1e-6)),
            rho_nonnegative=float(
                acceptance.get("rho_nonnegative", 1e-9)
            ),
        ),
    )
    return input_dir, options, config


__all__ = ["load_problem2_config"]
