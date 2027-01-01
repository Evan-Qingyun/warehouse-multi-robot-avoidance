"""等待与绕路冲突决策器单元测试。"""

import unittest
from math import isinf

from interfaces import GridMap
from reservation_table import ReservationTable
from cost_model import (
    PURE_TIME,
    DUAL_W1,
    DUAL_W2,
    CostWeights,
    path_cost,
    path_stats,
)
from conflict_resolver import (
    find_first_conflict,
    is_path_available,
    resolve_conflict,
)

class TestConflictResolver(unittest.TestCase):

    def setUp(self):
        self.grid = GridMap(
            width=5,
            height=5,
            obstacles=set(),
            starts={
                0: (0, 2),
                1: (2, 0),
            },
            goals={
                0: (4, 2),
                1: (2, 4),
            },
            scene_type="crossroad",
        )

        self.table = ReservationTable(self.grid)

        self.path0 = [
            (0, 2),
            (1, 2),
            (2, 2),
            (3, 2),
            (4, 2),
        ]

        self.path1 = [
            (2, 0),
            (2, 1),
            (2, 2),
            (2, 3),
            (2, 4),
        ]

        self.table.reserve_path(
            self.path0,
            robot_id=0,
        )

    def test_find_vertex_conflict(self):
        """能够找到十字路口顶点冲突。"""

        conflict = find_first_conflict(
            self.path1,
            self.table,
            robot_id=1,
        )

        self.assertIsNotNone(conflict)
        self.assertEqual(conflict.time, 2)
        self.assertEqual(conflict.with_robot, 0)
        self.assertEqual(conflict.position, (2, 2))
        self.assertEqual(conflict.conflict_type, "vertex")

    def test_find_edge_conflict(self):
        """能够找到迎面对换边冲突。"""

        table = ReservationTable(
            width=4,
            height=2,
        )

        table.reserve_path(
            [(0, 0), (1, 0)],
            robot_id=0,
        )

        conflict = find_first_conflict(
            [(1, 0), (0, 0)],
            table,
            robot_id=1,
        )

        self.assertIsNotNone(conflict)
        self.assertEqual(conflict.time, 0)
        self.assertEqual(conflict.with_robot, 0)
        self.assertEqual(conflict.position, (0, 0))
        self.assertEqual(conflict.conflict_type, "edge")

    def test_no_conflict(self):
        """没有预约时不生成决策日志。"""

        table = ReservationTable(self.grid)

        result = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=table,
        )

        self.assertEqual(result.path, self.path1)
        self.assertEqual(result.decision_log, [])

    def test_wait_is_cheaper(self):
        """短暂冲突时等待比绕路更便宜。"""

        result = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W1,
        )

        log = result.decision_log[0]

        self.assertEqual(log["chosen"], "wait")

        self.assertLess(
            log["wait_option_cost"],
            log["detour_option_cost"],
        )

        self.assertEqual(
            path_stats(result.path).wait_steps,
            1,
        )

        self.assertTrue(
            is_path_available(
                result.path,
                self.table,
            )
        )

    def test_high_wait_penalty_prefers_detour(self):
        """提高等待惩罚后应选择绕路。"""

        weights = CostWeights(
            w_time=1.0,
            w_turn=0.0,
            w_wait=10.0,
            w_startstop=0.0,
        )

        result = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=weights,
        )

        log = result.decision_log[0]

        self.assertEqual(log["chosen"], "detour")

        self.assertLess(
            log["detour_option_cost"],
            log["wait_option_cost"],
        )

        self.assertEqual(
            path_stats(result.path).wait_steps,
            0,
        )

    def test_decision_log_fields(self):
        """日志必须包含组内规定的七个字段。"""

        result = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W1,
        )

        log = result.decision_log[0]

        expected_fields = {
            "time",
            "with_robot",
            "position",
            "wait_option_cost",
            "detour_option_cost",
            "chosen",
            "reason",
        }

        self.assertEqual(
            set(log),
            expected_fields,
        )

        self.assertEqual(log["time"], 2)
        self.assertEqual(log["with_robot"], 0)
        self.assertEqual(log["position"], (2, 2))

        self.assertIsInstance(
            log["wait_option_cost"],
            float,
        )

        self.assertIsInstance(
            log["detour_option_cost"],
            float,
        )

        self.assertIn(
            log["chosen"],
            ("wait", "detour"),
        )

        self.assertTrue(log["reason"])

    def test_original_reservations_unchanged(self):
        """生成候选不能污染原始预约表。"""

        original_vertex = self.table.vertex.copy()
        original_edge = self.table.edge.copy()

        resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W1,
        )

        self.assertEqual(
            self.table.vertex,
            original_vertex,
        )

        self.assertEqual(
            self.table.edge,
            original_edge,
        )

    def test_all_weight_configs(self):
        """三组正式实验权重均可使用。"""

        for weights in (
            PURE_TIME,
            DUAL_W1,
            DUAL_W2,
        ):
            with self.subTest(weights=weights):

                result = resolve_conflict(
                    self.grid,
                    robot_id=1,
                    reservations=self.table,
                    weights=weights,
                )

                self.assertEqual(
                    result.path[0],
                    self.grid.starts[1],
                )

                self.assertEqual(
                    result.path[-1],
                    self.grid.goals[1],
                )

                self.assertTrue(
                    is_path_available(
                        result.path,
                        self.table,
                    )
                )

    def test_selected_cost_matches_path(self):
        """选中方案的日志代价必须与实际路径一致。"""

        result = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W2,
        )

        log = result.decision_log[0]

        selected_cost = (
            log["wait_option_cost"]
            if log["chosen"] == "wait"
            else log["detour_option_cost"]
        )

        self.assertAlmostEqual(
            path_cost(result.path, DUAL_W2),
            selected_cost,
        )

    def test_reproducible(self):
        """相同输入必须得到相同决策。"""

        first = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W1,
        )

        second = resolve_conflict(
            self.grid,
            robot_id=1,
            reservations=self.table,
            weights=DUAL_W1,
        )

        self.assertEqual(first, second)

    def test_wait_impossible_must_detour(self):
        """迎面冲突且无法原地等待时必须绕路。"""

        grid = GridMap(
            width=5,
            height=2,
            obstacles=set(),
            starts={0: (0, 0), 1: (3, 0)},
            goals={0: (4, 0), 1: (1, 0)},
            scene_type="narrow",
        )

        table = ReservationTable(grid)

        table.reserve_path(
            [
                (0, 0),
                (1, 0),
                (2, 0),
                (3, 0),
                (4, 0),
            ],
            robot_id=0,
        )

        result = resolve_conflict(
            grid,
            robot_id=1,
            reservations=table,
            weights=DUAL_W1,
        )

        log = result.decision_log[0]

        self.assertEqual(log["chosen"], "detour")

        self.assertTrue(
            isinf(log["wait_option_cost"])
        )

        self.assertTrue(
            any(y == 1 for x, y in result.path)
        )

    def test_both_options_impossible(self):
        """两种候选都不可行时必须报告失败。"""

        grid = GridMap(
            width=5,
            height=1,
            obstacles=set(),
            starts={0: (0, 0), 1: (3, 0)},
            goals={0: (4, 0), 1: (1, 0)},
            scene_type="narrow",
        )

        table = ReservationTable(grid)

        table.reserve_path(
            [
                (0, 0),
                (1, 0),
                (2, 0),
                (3, 0),
                (4, 0),
            ],
            robot_id=0,
        )

        with self.assertRaisesRegex(
            RuntimeError,
            r"scene narrow, robot 1",
        ):
            resolve_conflict(
                grid,
                robot_id=1,
                reservations=table,
                weights=DUAL_W1,
            )

    def test_invalid_max_time(self):
        """负数时间上限必须被拒绝。"""

        with self.assertRaises(ValueError):
            resolve_conflict(
                self.grid,
                robot_id=1,
                reservations=self.table,
                max_time=-1,
            )

if __name__ == "__main__":
    unittest.main()