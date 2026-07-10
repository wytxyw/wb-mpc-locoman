from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from experiments.baseline_smoke import (
    build_baseline_ocp,
    run_smoke,
    write_artifacts,
)
from utils.robot import B2_Z1


class BaselineModelTest(unittest.TestCase):
    def test_default_four_axis_dimensions_and_frames(self):
        robot = B2_Z1(reference_pose="standing_with_arm_up", arm_joints=4)
        robot.set_gait_sequence("stand", 0.8)

        self.assertEqual((robot.nq, robot.nv, robot.nj, robot.nf), (23, 22, 16, 15))
        self.assertEqual(
            [robot.model.frames[index].name for index in robot.foot_frames],
            ["FR_foot", "FL_foot", "RR_foot", "RL_foot"],
        )
        self.assertEqual(robot.model.frames[robot.arm_ee_frame].name, "gripperCenter")

    def test_static_problem_builds_without_viewer(self):
        _, ocp = build_baseline_ocp("static")
        self.assertEqual(int(ocp.opti.nx), 1226)
        self.assertEqual(int(ocp.opti.ng), 1773)
        self.assertEqual(int(ocp.opti.np), 273)


class BaselineSolverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.summary, cls.arrays = run_smoke(
            scenario="static",
            solver="ipopt",
            max_iter=500,
            tolerance=1e-6,
        )

    def test_static_ipopt_smoke_converges(self):
        self.assertTrue(self.summary["success"], self.summary)
        self.assertEqual(self.summary["solver_status"], "Solve_Succeeded")
        self.assertLessEqual(self.summary["primal_feasibility"], 1e-3)

    def test_result_manifest_and_raw_artifacts(self):
        with tempfile.TemporaryDirectory() as directory:
            output_dir = Path(directory)
            write_artifacts(output_dir, self.summary, self.arrays)
            expected = {
                "manifest.json",
                "config.json",
                "residuals.json",
                "raw_result.npz",
                "solver.log",
            }
            self.assertEqual({path.name for path in output_dir.iterdir()}, expected)
            manifest = json.loads((output_dir / "manifest.json").read_text())
            self.assertTrue(manifest["success"])
            self.assertEqual(len(manifest["outputs"]), 4)


if __name__ == "__main__":
    unittest.main()
