"""Command-line runner for RoLoMa NLP Problem 1 experiments."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path

from roloma.model import RoLoMaModel
from roloma.problem1 import (
    solve_problem1,
    write_problem1_artifacts,
)
from tasks.problem1 import load_problem1_config


def run(config_path: Path, output_dir: Path):
    model = RoLoMaModel()
    task, options, config = load_problem1_config(config_path, model)
    output_dir.mkdir(parents=True, exist_ok=True)
    options = replace(
        options, solver_log_path=str(output_dir / "solver.log")
    )
    result = solve_problem1(model, task, options)
    write_problem1_artifacts(
        output_dir,
        result,
        task,
        options,
        source_config=config,
        source_config_path=str(config_path),
    )
    return result


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument(
        "--allow-failure",
        action="store_true",
        help="Write diagnostics and return zero even if the Phase 2 gate fails.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    result = run(args.config, args.output_dir)
    manifest = json.loads((args.output_dir / "manifest.json").read_text())
    passed = bool(manifest["accepted"])
    print(
        f"status={result.solver.status} success={result.solver.success} "
        f"objective={result.solver.objective_value} "
        f"iterations={result.solver.iteration_count} "
        f"primal_feasibility={result.residuals.primal_feasibility:.3e} "
        f"phase2_gate={passed}"
    )
    return 0 if passed or args.allow_failure else 1


if __name__ == "__main__":
    raise SystemExit(main())
