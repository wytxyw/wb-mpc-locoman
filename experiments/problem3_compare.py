"""Reproduce the predefined NLP1/NLP3 standing-reach comparison."""

from __future__ import annotations

import argparse
from dataclasses import replace
import datetime as dt
import hashlib
import json
import platform
from pathlib import Path
import subprocess
from typing import Any

import numpy as np

from robustness.suf_problem2 import analyze_suf, write_suf_artifacts
from roloma.model import RoLoMaModel
from roloma.problem1 import solve_problem1, write_problem1_artifacts
from roloma.problem3 import (
    compare_problem1_and_problem3,
    problem2_options_from_problem3,
    solve_problem3,
    write_problem3_artifacts,
)
from tasks.problem1 import load_problem1_config
from tasks.problem3 import load_problem3_config


def _write_json(path: Path, value: Any) -> None:
    path.write_text(json.dumps(value, indent=2) + "\n")


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _git_metadata() -> tuple[str, bool]:
    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], text=True
        ).strip()
        dirty = bool(
            subprocess.check_output(
                ["git", "status", "--porcelain"], text=True
            ).strip()
        )
        return commit, dirty
    except (OSError, subprocess.CalledProcessError):
        return "NOT VERIFIED", True


def _write_comparison_plot(raw_path: Path, output_path: Path) -> None:
    import matplotlib.pyplot as plt

    with np.load(raw_path, allow_pickle=False) as arrays:
        time = arrays["time"]
        p1_rho = arrays["problem1_rho"]
        p3_rho = arrays["problem3_independent_rho"]
    figure, axis = plt.subplots(figsize=(6.4, 3.6))
    axis.plot(time, p1_rho, marker="o", label="NLP1 + independent NLP2")
    axis.plot(
        time,
        p3_rho,
        marker="x",
        linestyle="--",
        label="NLP3 + independent NLP2",
    )
    axis.set_xlabel("time [s]")
    axis.set_ylabel("SUF rho [N]")
    axis.grid(True, alpha=0.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(output_path, dpi=160)
    plt.close(figure)


def run(config_path: Path, output_dir: Path) -> dict[str, Any]:
    """Solve both methods, independently re-evaluate SUF, and compare."""
    model = RoLoMaModel()
    task_config_path, problem3_options, problem3_config = (
        load_problem3_config(config_path)
    )
    task, problem1_options, problem1_config = load_problem1_config(
        task_config_path, model
    )
    if int(problem3_config.get("seed", task.seed)) != task.seed:
        raise ValueError("Problem 3 seed differs from Problem 1 task seed")

    output_dir.mkdir(parents=True, exist_ok=True)
    p1_dir = output_dir / "nlp1"
    p1_suf_dir = output_dir / "nlp1_independent_suf"
    p3_dir = output_dir / "nlp3"
    p3_suf_dir = output_dir / "nlp3_independent_suf"
    for directory in (p1_dir, p1_suf_dir, p3_dir, p3_suf_dir):
        directory.mkdir(parents=True, exist_ok=True)

    p1_run_options = replace(
        problem1_options, solver_log_path=str(p1_dir / "solver.log")
    )
    problem1 = solve_problem1(model, task, p1_run_options)
    write_problem1_artifacts(
        p1_dir,
        problem1,
        task,
        p1_run_options,
        source_config=problem1_config,
        source_config_path=str(task_config_path),
    )

    p1_suf_options = problem2_options_from_problem3(
        problem3_options,
        solver_log_path=str(p1_suf_dir / "solver.log"),
    )
    problem1_suf = analyze_suf(model, problem1, task, p1_suf_options)
    p1_suf_config = {
        "schema_version": 1,
        "name": "phase_04_nlp1_independent_suf",
        "input_experiment": task.name,
        "input_trajectory_dir": str(p1_dir),
        "seed": task.seed,
    }
    write_suf_artifacts(
        p1_suf_dir,
        problem1_suf,
        task,
        p1_suf_options,
        source_config=p1_suf_config,
        source_config_path=str(config_path),
        input_trajectory_dir=p1_dir,
    )

    p3_run_options = replace(
        problem3_options, solver_log_path=str(p3_dir / "solver.log")
    )
    problem3 = solve_problem3(
        model,
        task,
        problem1_options,
        p3_run_options,
        warm_start=problem1,
        warm_start_suf=problem1_suf,
    )
    write_problem3_artifacts(
        p3_dir,
        problem3,
        task,
        problem1_options,
        p3_run_options,
        source_config=problem3_config,
        source_config_path=str(config_path),
    )

    p3_suf_options = problem2_options_from_problem3(
        problem3_options,
        solver_log_path=str(p3_suf_dir / "solver.log"),
    )
    problem3_independent_suf = analyze_suf(
        model, problem3.trajectory, task, p3_suf_options
    )
    p3_suf_config = {
        "schema_version": 1,
        "name": "phase_04_nlp3_independent_suf",
        "input_experiment": task.name,
        "input_trajectory_dir": str(p3_dir),
        "seed": task.seed,
    }
    write_suf_artifacts(
        p3_suf_dir,
        problem3_independent_suf,
        task,
        p3_suf_options,
        source_config=p3_suf_config,
        source_config_path=str(config_path),
        input_trajectory_dir=p3_dir,
    )

    repeat_options = replace(
        problem3_options,
        solver_log_path=str(output_dir / "nlp3_repeat_solver.log"),
    )
    problem3_repeat = solve_problem3(
        model,
        task,
        problem1_options,
        repeat_options,
        warm_start=problem1,
        warm_start_suf=problem1_suf,
    )
    comparison = compare_problem1_and_problem3(
        model,
        task,
        problem1,
        problem1_suf,
        problem3,
        problem3_independent_suf,
        problem1_options,
        problem3_options,
        problem3_repeat,
    )

    config_output_path = output_dir / "config.json"
    comparison_path = output_dir / "comparison.json"
    raw_path = output_dir / "raw_comparison.npz"
    plot_path = output_dir / "suf_comparison.png"
    _write_json(config_output_path, problem3_config)
    _write_json(comparison_path, comparison)
    np.savez_compressed(
        raw_path,
        time=problem1_suf.time,
        problem1_rho=problem1_suf.rho,
        problem3_joint_rho=problem3.suf.rho,
        problem3_independent_rho=problem3_independent_suf.rho,
        problem1_tau=problem1.tau,
        problem3_tau=problem3.trajectory.tau,
        problem1_contact_forces=problem1.contact_forces,
        problem3_contact_forces=problem3.trajectory.contact_forces,
    )
    _write_comparison_plot(raw_path, plot_path)

    commit, dirty = _git_metadata()
    output_files = sorted(
        path
        for path in output_dir.rglob("*")
        if path.is_file() and path != output_dir / "manifest.json"
    )
    manifest = {
        "git_commit": commit,
        "git_dirty": dirty,
        "experiment": problem3_config["name"],
        "method": "roloma_nlp_problem_1_vs_problem_3",
        "config": config_output_path.name,
        "configuration_file": str(config_path),
        "seed": task.seed,
        "random_seed": task.seed,
        "timestamp_utc": dt.datetime.now(dt.UTC).isoformat(),
        "machine": platform.platform(),
        "python_version": platform.python_version(),
        "phase_status": comparison["phase_status"],
        "accepted": comparison["correctness_and_nonworse_passed"],
        "strong_improvement_supported": comparison[
            "strong_improvement_supported"
        ],
        "comparison": comparison,
        "outputs": [
            {
                "path": str(path.relative_to(output_dir)),
                "sha256": _sha256(path),
            }
            for path in output_files
        ],
    }
    _write_json(output_dir / "manifest.json", manifest)
    return comparison


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument(
        "--allow-failure",
        action="store_true",
        help="Return zero while preserving a failed comparison artifact.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    comparison = run(args.config, args.output_dir)
    robustness = comparison["robustness"]
    print(
        f"phase_status={comparison['phase_status']} "
        f"accepted={comparison['correctness_and_nonworse_passed']} "
        f"nlp1_sum_rho={robustness['problem1_sum_rho_n']:.9g} "
        f"nlp3_sum_rho={robustness['problem3_independent_sum_rho_n']:.9g} "
        f"improvement_percent={robustness['improvement_percent']:.6g}"
    )
    passed = bool(comparison["correctness_and_nonworse_passed"])
    return 0 if passed or args.allow_failure else 1


if __name__ == "__main__":
    raise SystemExit(main())
