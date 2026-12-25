"""C 的批量评测测试：用可注入的假后端验证 CSV、权重和失败记录，不依赖 A/B 文件。"""

import csv
import json
import shutil
import unittest
import uuid
from contextlib import contextmanager
from pathlib import Path

import batch_runner as runner
from interfaces import GridMap, PlanResult

REPO_ROOT = Path(__file__).resolve().parents[1]


@contextmanager
def temp_workspace_dir():
    """在工作区 tests/ 下创建本次测试的临时目录，用完删除（避免依赖系统临时目录权限）。"""
    path = REPO_ROOT / "tests" / f"_c_tmp_{uuid.uuid4().hex}"
    path.mkdir(parents=False, exist_ok=False)
    try:
        yield path
    finally:
        shutil.rmtree(path, ignore_errors=True)


class FakeBackend:
    """模拟 A/B 的公共接口：独立 A* 在 (2,2) 产生顶点冲突，协同方案等待 3 步避开。"""

    def __init__(self, fail_cooperative: bool = False):
        self.fail_cooperative = fail_cooperative
        self.calls = []

    def load_scene(self, scene):
        return GridMap(
            width=5,
            height=5,
            obstacles=set(),
            starts={0: (0, 2), 1: (2, 0)},
            goals={0: (4, 2), 1: (2, 4)},
            scene_type=scene,
        )

    def plan_independent(self, grid):
        paths = {
            0: [(0, 2), (1, 2), (2, 2), (3, 2), (4, 2)],
            1: [(2, 0), (2, 1), (2, 2), (2, 3), (2, 4)],
        }
        return PlanResult(
            paths=paths,
            makespan=4,
            wait_steps={0: 0, 1: 0},
            turn_count={0: 0, 1: 0},
        )

    def plan_cooperative(self, grid, weights, use_resolver):
        if self.fail_cooperative:
            raise RuntimeError("forced cooperative failure")
        self.calls.append(
            {"weights": dict(weights or {}), "use_resolver": bool(use_resolver)}
        )
        paths = {
            0: [(0, 2), (1, 2), (2, 2), (3, 2), (4, 2)],
            1: [(2, 0), (2, 0), (2, 0), (2, 0), (2, 1), (2, 2), (2, 3), (2, 4)],
        }
        return PlanResult(
            paths=paths,
            makespan=7,
            wait_steps={0: 0, 1: 3},
            turn_count={0: 0, 1: 0},
            decision_log=[],
        )


class BatchRunnerTests(unittest.TestCase):
    def test_main_batch_writes_exact_csv_and_calls_expected_weights(self):
        backend = FakeBackend()
        with temp_workspace_dir() as tmp:
            out_path = Path(tmp) / "results" / "main_table.csv"
            result = runner.run_batch(
                runner.DEFAULT_SCENES,
                runner.default_main_planners(),
                backend,
                out_path,
            )

            self.assertEqual(result.failures, [])
            self.assertEqual(result.warnings, [])
            self.assertEqual(len(result.rows), 9)

            with out_path.open(encoding="utf-8", newline="") as handle:
                reader = csv.DictReader(handle)
                self.assertEqual(reader.fieldnames, runner.CSV_FIELDS)
                csv_rows = list(reader)
            self.assertEqual(len(csv_rows), 9)

            independent = csv_rows[0]
            self.assertEqual(
                (independent["scene"], independent["planner"]),
                ("crossroad", "independent_astar"),
            )
            self.assertEqual(independent["conflicts"], "1")
            self.assertEqual(independent["success_rate"], "0.0")
            self.assertEqual(independent["makespan"], "4")

            cooperative_time = csv_rows[1]
            self.assertEqual(cooperative_time["planner"], "cooperative_time")
            self.assertEqual(cooperative_time["conflicts"], "0")
            self.assertEqual(cooperative_time["success_rate"], "1.0")
            self.assertEqual(cooperative_time["makespan"], "7")
            self.assertEqual(cooperative_time["total_waits"], "3")

            dual = csv_rows[2]
            self.assertEqual(dual["planner"], "cooperative_dual_w1")
            self.assertEqual(dual["conflicts"], "0")
            self.assertEqual(dual["success_rate"], "1.0")

            # 六个协同配置调用：3 场景 × 2 个协同 planner
            self.assertEqual(len(backend.calls), 6)
            self.assertEqual(backend.calls[0], {
                "weights": runner.PURE_TIME_WEIGHTS, "use_resolver": False
            })
            self.assertEqual(backend.calls[1], {
                "weights": runner.DUAL_W1_WEIGHTS, "use_resolver": True
            })

            report = json.loads(Path(result.report_path).read_text(encoding="utf-8"))
            self.assertEqual(report["row_count"], 9)
            self.assertEqual(
                report["conflict_breakdown"]["crossroad"]["independent_astar"],
                {"vertex": 1, "edge": 0},
            )
            self.assertEqual(
                report["conflict_breakdown"]["crossroad"]["cooperative_dual_w1"],
                {"vertex": 0, "edge": 0},
            )

    def test_ablation_config_loads_three_fixed_weight_profiles(self):
        configs = runner.load_planner_configs(
            REPO_ROOT / "ablation_configs" / "ablation.json"
        )
        self.assertEqual(
            [cfg.name for cfg in configs],
            ["cooperative_time", "cooperative_dual_w1", "cooperative_dual_w2"],
        )
        self.assertEqual(dict(configs[0].weights), runner.PURE_TIME_WEIGHTS)
        self.assertEqual(dict(configs[1].weights), runner.DUAL_W1_WEIGHTS)
        self.assertEqual(dict(configs[2].weights), runner.DUAL_W2_WEIGHTS)
        self.assertEqual(
            [cfg.use_resolver for cfg in configs], [False, True, True]
        )

        with temp_workspace_dir() as tmp:
            backend = FakeBackend()
            result = runner.run_batch(
                ("crossroad",),
                configs,
                backend,
                Path(tmp) / "ablation_weights.csv",
            )
            self.assertEqual(len(result.rows), 3)
            self.assertEqual(result.failures, [])
            self.assertEqual(len(backend.calls), 3)

    def test_cooperative_failure_is_recorded_not_swallowed(self):
        backend = FakeBackend(fail_cooperative=True)
        with temp_workspace_dir() as tmp:
            result = runner.run_batch(
                ("crossroad",),
                runner.default_main_planners(),
                backend,
                Path(tmp) / "main_table.csv",
            )
            self.assertEqual(len(result.rows), 1)
            self.assertEqual(result.rows[0].planner, "independent_astar")
            self.assertEqual(len(result.failures), 2)
            self.assertTrue(
                all("forced cooperative failure" in item["error"] for item in result.failures)
            )
            report = json.loads(Path(result.report_path).read_text(encoding="utf-8"))
            self.assertEqual(len(report["failures"]), 2)

    def test_invalid_plan_statistics_produce_warning(self):
        class BadStatsBackend(FakeBackend):
            def plan_cooperative(self, grid, weights, use_resolver):
                plan = super().plan_cooperative(grid, weights, use_resolver)
                plan.wait_steps = {0: 0, 1: 0}  # 实际为 3，校验应发现问题
                return plan

        with temp_workspace_dir() as tmp:
            result = runner.run_batch(
                ("crossroad",),
                [runner.default_main_planners()[1]],
                BadStatsBackend(),
                Path(tmp) / "main_table.csv",
            )
            self.assertEqual(len(result.warnings), 1)
            self.assertEqual(result.rows[0].success_rate, 0.0)
            self.assertTrue(
                any("wait_steps" in issue for issue in result.warnings[0]["issues"])
            )


if __name__ == "__main__":
    unittest.main()
