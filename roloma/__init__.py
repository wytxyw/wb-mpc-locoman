"""Paper-traceable RoLoMa reproduction components."""

from .constraints import (
    bounds_violation,
    friction_pyramid,
    friction_violation,
    stack_friction_pyramids,
)
from .model import RoLoMaModel
from .problem1 import (
    Problem1Options,
    TrajectoryResult,
    solve_problem1,
    validate_result,
    write_problem1_artifacts,
)

__all__ = [
    "RoLoMaModel",
    "Problem1Options",
    "TrajectoryResult",
    "bounds_violation",
    "friction_pyramid",
    "friction_violation",
    "stack_friction_pyramids",
    "solve_problem1",
    "validate_result",
    "write_problem1_artifacts",
]
