"""Load, verify, and optionally visualize a saved Problem 1 trajectory."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
import json
from pathlib import Path
import time

import numpy as np

from roloma.model import RoLoMaModel
from roloma.problem1 import (
    load_problem1_artifacts,
    result_meets_problem1_acceptance,
    validate_result,
)
from tasks.problem1 import load_problem1_config


@dataclass(frozen=True)
class ReplaySummary:
    knots: int
    duration: float
    accepted: bool
    maximum_saved_recomputed_residual_delta: float


def replay_problem1(
    output_dir: Path,
    *,
    visualize: bool = False,
    playback_rate: float = 1.0,
) -> ReplaySummary:
    """Replay an artifact after hash, shape, schedule, and residual checks."""
    if not np.isfinite(playback_rate) or playback_rate <= 0.0:
        raise ValueError("playback_rate must be finite and positive")
    output_dir = Path(output_dir)
    result = load_problem1_artifacts(output_dir)
    model = RoLoMaModel()
    task, options, _ = load_problem1_config(output_dir / "config.json", model)
    if not np.array_equal(result.time, task.time):
        raise ValueError("Saved time grid does not match config.json")
    if not np.array_equal(result.contact_active, task.contacts.active):
        raise ValueError("Saved contact schedule does not match config.json")
    if not np.array_equal(result.foot_targets, task.contacts.foot_targets):
        raise ValueError("Saved foot targets do not match config.json")

    recomputed = validate_result(model, task, result, options)
    saved_values = result.residuals.to_dict()
    recomputed_values = recomputed.to_dict()
    residual_delta = max(
        abs(saved_values[key] - recomputed_values[key])
        for key in saved_values
    )
    replayed_result = replace(result, residuals=recomputed)
    accepted = result_meets_problem1_acceptance(replayed_result, options)
    manifest = json.loads((output_dir / "manifest.json").read_text())
    if accepted != bool(manifest["accepted"]):
        raise ValueError("Recomputed acceptance does not match manifest")

    if visualize:
        robot_wrapper = model.robot.robot
        robot_wrapper.initViewer()
        robot_wrapper.loadViewerModel("roloma_problem1")
        for knot, configuration in enumerate(result.q):
            robot_wrapper.display(configuration)
            if knot + 1 < result.time.size:
                delay = (result.time[knot + 1] - result.time[knot]) / playback_rate
                time.sleep(float(delay))

    return ReplaySummary(
        knots=int(result.time.size),
        duration=float(result.time[-1] - result.time[0]),
        accepted=accepted,
        maximum_saved_recomputed_residual_delta=float(residual_delta),
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--visualize", action="store_true")
    parser.add_argument("--playback-rate", type=float, default=1.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    summary = replay_problem1(
        args.output_dir,
        visualize=args.visualize,
        playback_rate=args.playback_rate,
    )
    print(asdict(summary))
    return 0 if summary.accepted else 1


if __name__ == "__main__":
    raise SystemExit(main())
