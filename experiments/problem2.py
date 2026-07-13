"""Run fixed-trajectory RoLoMa NLP Problem 2 and save its SUF curve."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path

from robustness.suf_problem2 import analyze_suf, write_suf_artifacts
from roloma.model import RoLoMaModel
from roloma.problem1 import load_problem1_artifacts
from tasks.problem1 import load_problem1_config
from tasks.problem2 import load_problem2_config


def run(config_path: Path, output_dir: Path):
    model = RoLoMaModel()
    input_dir, options, config = load_problem2_config(config_path)
    trajectory = load_problem1_artifacts(input_dir)
    task, _, _ = load_problem1_config(input_dir / "config.json", model)
    if int(config.get("seed", task.seed)) != task.seed:
        raise ValueError("Problem 2 seed differs from fixed trajectory seed")
    if task.name != str(config.get("input_experiment", task.name)):
        raise ValueError("Configured input experiment does not match artifact")
    output_dir.mkdir(parents=True, exist_ok=True)
    options = replace(
        options, solver_log_path=str(output_dir / "solver.log")
    )
    result = analyze_suf(model, trajectory, task, options)
    write_suf_artifacts(
        output_dir,
        result,
        task,
        options,
        source_config=config,
        source_config_path=str(config_path),
        input_trajectory_dir=input_dir,
    )
    return result


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument(
        "--allow-failure",
        action="store_true",
        help="Write diagnostics and return zero even if the Phase 3 gate fails.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    result = run(args.config, args.output_dir)
    manifest = json.loads((args.output_dir / "manifest.json").read_text())
    passed = bool(manifest["accepted"])
    print(
        f"status={result.solver.status} success={result.solver.success} "
        f"objective_sum_rho={result.solver.objective_value:.9g} "
        f"rho_min={result.rho.min():.9g} rho_max={result.rho.max():.9g} "
        f"iterations={result.solver.iteration_count} "
        f"primal_feasibility={result.residuals.primal_feasibility:.3e} "
        f"phase3_gate={passed}"
    )
    return 0 if passed or args.allow_failure else 1


if __name__ == "__main__":
    raise SystemExit(main())
