"""C 的指标与 PlanResult 校验单元测试。"""

import unittest

from conflict_detector import detect_conflicts
from interfaces import EvalRow, GridMap, PlanResult
from metrics import (
    compute_eval_row,
    compute_makespan,
    computed_turn_counts,
    computed_wait_steps,
    path_startstop_count,
    path_turns,
    path_waits,
    plan_total_turns,
    plan_total_waits,
    validate_path,
    validate_plan,
)


class MetricsTests(unittest.TestCase):
    def test_path_waits_and_turns_and_startstop(self):
        straight = [(0, 0), (1, 0), (2, 0)]
        self.assertEqual(path_waits(straight), 0)
        self.assertEqual(path_turns(straight), 0)
        self.assertEqual(path_startstop_count(straight), 0)

        path = [(0, 0), (1, 0), (1, 0), (1, 0), (1, 1), (2, 1)]
        self.assertEqual(path_waits(path), 2)
        # right -> wait -> wait -> down -> right：两次实际方向变化
        self.assertEqual(path_turns(path), 2)
        # M W W M M -> 2 次启停切换
        self.assertEqual(path_startstop_count(path), 2)

    def test_waits_do_not_reset_last_move_direction(self):
        path = [(0, 0), (1, 0), (2, 0), (2, 0), (2, 1)]
        self.assertEqual(path_turns(path), 1)
        self.assertEqual(path_waits(path), 1)

    def test_empty_or_single_point_path_metrics(self):
        self.assertEqual(path_waits([]), 0)
        self.assertEqual(path_turns([]), 0)
        self.assertEqual(path_startstop_count([]), 0)
        self.assertEqual(path_waits([(0, 0)]), 0)

    def _simple_grid(self):
        return GridMap(
            width=3,
            height=3,
            obstacles={(1, 1)},
            starts={0: (0, 0), 1: (2, 2)},
            goals={0: (2, 0), 1: (0, 2)},
            scene_type="crossroad",
        )

    def test_validate_path_valid_wait_and_errors(self):
        grid = self._simple_grid()
        self.assertEqual(validate_path(grid, 0, [(0, 0), (1, 0), (2, 0)]), [])
        self.assertEqual(
            validate_path(grid, 0, [(0, 0), (0, 0), (1, 0), (2, 0)]), []
        )

        wrong_start = validate_path(grid, 0, [(0, 1), (1, 0), (2, 0)])
        self.assertTrue(any("starts" in error for error in wrong_start))

        wrong_goal = validate_path(grid, 0, [(0, 0), (1, 0)])
        self.assertTrue(any("ends" in error for error in wrong_goal))

        jump = validate_path(grid, 0, [(0, 0), (2, 0)])
        self.assertTrue(any("illegal move" in error for error in jump))

        obstacle = validate_path(grid, 0, [(0, 0), (1, 0), (1, 1), (1, 2), (2, 2)])
        self.assertTrue(any("obstacle" in error for error in obstacle))

        outside = validate_path(grid, 0, [(0, 0), (3, 0), (2, 0)])
        self.assertTrue(any("out of bounds" in error for error in outside))

    def test_validate_plan_consistent_and_inconsistent(self):
        grid = GridMap(
            width=4,
            height=4,
            obstacles=set(),
            starts={0: (0, 0)},
            goals={0: (2, 1)},
            scene_type="warehouse",
        )
        path = [(0, 0), (1, 0), (1, 0), (1, 1), (2, 1)]
        valid = PlanResult(
            paths={0: path},
            makespan=compute_makespan({0: path}),
            wait_steps={0: path_waits(path)},
            turn_count={0: path_turns(path)},
        )
        self.assertEqual(validate_plan(grid, valid), [])
        self.assertEqual(computed_wait_steps(valid), {0: 1})
        self.assertEqual(computed_turn_counts(valid), {0: 2})
        self.assertEqual(plan_total_waits(valid), 1)
        self.assertEqual(plan_total_turns(valid), 2)

        bad = PlanResult(
            paths={0: path},
            makespan=99,
            wait_steps={0: 0},
            turn_count={0: 0},
        )
        errors = validate_plan(grid, bad)
        self.assertTrue(any("makespan" in error for error in errors))
        self.assertTrue(any("wait_steps" in error for error in errors))
        self.assertTrue(any("turn_count" in error for error in errors))

        missing = PlanResult(paths={}, makespan=0)
        self.assertTrue(any("missing path" in error for error in validate_plan(grid, missing)))

    def test_compute_eval_row_success_and_conflict_cases(self):
        # 两车在 (1,1)、t=1 交叉：路径都合法，但存在 1 个 vertex 冲突。
        grid = GridMap(
            width=3,
            height=3,
            obstacles=set(),
            starts={0: (0, 1), 1: (1, 0)},
            goals={0: (2, 1), 1: (1, 2)},
            scene_type="crossroad",
        )
        paths = {
            0: [(0, 1), (1, 1), (2, 1)],
            1: [(1, 0), (1, 1), (1, 2)],
        }
        plan = PlanResult(
            paths=paths,
            makespan=2,
            wait_steps={0: 0, 1: 0},
            turn_count={0: 0, 1: 0},
        )
        self.assertEqual(validate_plan(grid, plan), [])
        self.assertEqual(len(detect_conflicts(plan.paths)), 1)
        row = compute_eval_row("crossroad", "independent_astar", grid, plan)
        self.assertEqual(
            row,
            EvalRow(
                scene="crossroad",
                planner="independent_astar",
                conflicts=1,
                success_rate=0.0,
                makespan=2,
                total_turns=0,
                total_waits=0,
            ),
        )

        # 合法、零冲突、带等待和转弯的单机器人路径 -> success_rate=1.0。
        grid2 = GridMap(
            width=4,
            height=4,
            obstacles=set(),
            starts={0: (0, 0)},
            goals={0: (2, 1)},
            scene_type="narrow",
        )
        path = [(0, 0), (1, 0), (1, 0), (1, 1), (2, 1)]
        plan2 = PlanResult(
            paths={0: path},
            makespan=4,
            wait_steps={0: 1},
            turn_count={0: 2},
        )
        row2 = compute_eval_row("narrow", "cooperative_dual_w1", grid2, plan2)
        self.assertEqual(row2.conflicts, 0)
        self.assertEqual(row2.success_rate, 1.0)
        self.assertEqual(row2.makespan, 4)
        self.assertEqual(row2.total_turns, 2)
        self.assertEqual(row2.total_waits, 1)


if __name__ == "__main__":
    unittest.main()
