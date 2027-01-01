"""固定优先级协同规划测试。"""

from copy import deepcopy
from itertools import combinations
import unittest

from cooperative_planner import plan_cooperative
from cost_model import DUAL_W1, DUAL_W2, PURE_TIME
from interfaces import GridMap, PlanResult

class TestCooperativePlanner(unittest.TestCase):

    def setUp(self):
        self.grid = GridMap(
            width=3,
            height=3,
            obstacles=set(),
            starts={0: (0, 1), 1: (1, 0)},
            goals={0: (2, 1), 1: (1, 2)},
            scene_type="crossroad",
        )

    def assert_valid_plan(self, grid, plan):
        self.assertIsInstance(plan, PlanResult)
        self.assertEqual(set(plan.paths), set(grid.starts))
        self.assertEqual(set(plan.wait_steps), set(grid.starts))
        self.assertEqual(set(plan.turn_count), set(grid.starts))

        for robot_id, path in plan.paths.items():
            self.assertTrue(path)
            self.assertEqual(path[0], grid.starts[robot_id])
            self.assertEqual(path[-1], grid.goals[robot_id])

            waits = 0
            turns = 0
            previous_direction = None

            for x, y in path:
                self.assertTrue(0 <= x < grid.width)
                self.assertTrue(0 <= y < grid.height)
                self.assertNotIn((x, y), grid.obstacles)

            for start, goal in zip(path, path[1:]):
                direction = (
                    goal[0] - start[0],
                    goal[1] - start[1],
                )
                distance = abs(direction[0]) + abs(direction[1])
                self.assertIn(distance, (0, 1))

                if distance == 0:
                    waits += 1
                    continue

                if (
                    previous_direction is not None
                    and direction != previous_direction
                ):
                    turns += 1

                previous_direction = direction

            self.assertEqual(plan.wait_steps[robot_id], waits)
            self.assertEqual(plan.turn_count[robot_id], turns)

        for first, second in combinations(sorted(plan.paths), 2):
            path_a = plan.paths[first]
            path_b = plan.paths[second]
            overlap = min(len(path_a), len(path_b))

            for time in range(overlap):
                self.assertNotEqual(
                    path_a[time],
                    path_b[time],
                    msg=f"vertex conflict at time {time}",
                )

            for time in range(overlap - 1):
                swapped = (
                    path_a[time] == path_b[time + 1]
                    and path_b[time] == path_a[time + 1]
                )
                self.assertFalse(
                    swapped,
                    msg=f"edge conflict at time {time}",
                )

        expected_makespan = max(
            (len(path) - 1 for path in plan.paths.values()),
            default=0,
        )
        self.assertEqual(plan.makespan, expected_makespan)

    def test_crossroad_waits_and_statistics(self):
        plan = plan_cooperative(self.grid)

        self.assert_valid_plan(self.grid, plan)
        self.assertEqual(list(plan.paths), [0, 1])
        self.assertEqual(plan.wait_steps, {0: 0, 1: 1})
        self.assertEqual(plan.turn_count, {0: 0, 1: 0})
        self.assertEqual(plan.makespan, 3)
        self.assertEqual(plan.decision_log, [])

    def test_custom_priority(self):
        plan = plan_cooperative(self.grid, priority=[1, 0])

        self.assert_valid_plan(self.grid, plan)
        self.assertEqual(list(plan.paths), [1, 0])
        self.assertEqual(plan.wait_steps, {1: 0, 0: 1})

    def test_default_priority_sorts_robot_ids(self):
        self.grid.starts = {1: (1, 0), 0: (0, 1)}
        self.grid.goals = {1: (1, 2), 0: (2, 1)}

        plan = plan_cooperative(self.grid)

        self.assert_valid_plan(self.grid, plan)
        self.assertEqual(list(plan.paths), [0, 1])

    def test_all_weight_configs(self):
        for weights in (PURE_TIME, DUAL_W1, DUAL_W2):
            with self.subTest(weights=weights):
                plan = plan_cooperative(
                    self.grid,
                    weights=weights,
                    use_resolver=False,
                )
                self.assert_valid_plan(self.grid, plan)

    def test_reproducible_and_preserves_grid(self):
        original = deepcopy(self.grid)

        first = plan_cooperative(self.grid)
        second = plan_cooperative(self.grid)

        self.assertEqual(first, second)
        self.assertEqual(self.grid, original)

    def test_invalid_priority(self):
        invalid_priorities = (
            [],
            [0],
            [0, 0],
            [0, 2],
            [0, 1, 1],
        )

        for priority in invalid_priorities:
            with self.subTest(priority=priority):
                with self.assertRaises(ValueError):
                    plan_cooperative(
                        self.grid,
                        priority=priority,
                    )

    def test_mismatched_robot_ids(self):
        self.grid.goals = {0: (2, 1)}

        with self.assertRaisesRegex(ValueError, "same robot ids"):
            plan_cooperative(self.grid)

    def test_failure_reports_scene_and_robot(self):
        grid = GridMap(
            width=3,
            height=1,
            obstacles={(1, 0)},
            starts={0: (0, 0)},
            goals={0: (2, 0)},
            scene_type="narrow",
        )

        with self.assertRaisesRegex(
            RuntimeError,
            r"scene narrow, robot 0",
        ):
            plan_cooperative(grid)

    def test_reverse_edge_avoided(self):
        """检查迎面对换冲突，低优先级机器人必须绕行。"""
        grid = GridMap(
            width=5,
            height=2,
            obstacles=set(),
            starts={0: (0, 0), 1: (3, 0)},
            goals={0: (4, 0), 1: (1, 0)},
            scene_type="narrow",
        )

        plan = plan_cooperative(grid)

        # 检查所有机器人的路径是否合法、是否存在冲突。
        self.assert_valid_plan(grid, plan)

        # 高优先级机器人沿第一行直行。
        self.assertEqual(
            plan.paths[0],
            [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)],
        )

        # 低优先级机器人必须进入第二行避让。
        self.assertTrue(
            any(y == 1 for x, y in plan.paths[1])
        )
        
    def test_single_robot_obstacle_and_turns(self):
        grid = GridMap(
            width=3,
            height=2,
            obstacles={(1, 0)},
            starts={0: (0, 0)},
            goals={0: (2, 0)},
            scene_type="warehouse",
        )

        plan = plan_cooperative(grid)

        self.assert_valid_plan(grid, plan)
        self.assertEqual(plan.makespan, 4)
        self.assertEqual(plan.wait_steps[0], 0)
        self.assertEqual(plan.turn_count[0], 2)

    def test_empty_robot_set(self):
        grid = GridMap(
            width=3,
            height=3,
            obstacles=set(),
            starts={},
            goals={},
            scene_type="warehouse",
        )

        plan = plan_cooperative(grid)

        self.assert_valid_plan(grid, plan)
        self.assertEqual(plan.paths, {})
        self.assertEqual(plan.makespan, 0)

    def test_resolver_enabled(self):
        """启用决策器后应正常返回完整规划结果。"""
        plan = plan_cooperative(
            self.grid,
            weights=DUAL_W1,
            use_resolver=True,
        )

        self.assert_valid_plan(self.grid, plan)
        self.assertTrue(plan.decision_log)

    def test_resolver_disabled_empty_log(self):
        """关闭决策器时日志必须为空。"""
        plan = plan_cooperative(
            self.grid,
            weights=DUAL_W1,
            use_resolver=False,
        )

        self.assert_valid_plan(self.grid, plan)
        self.assertEqual(plan.decision_log, [])

    def test_resolver_all_weight_configs(self):
        """三组权重均能与决策器正常配合。"""
        for weights in (PURE_TIME, DUAL_W1, DUAL_W2):
            with self.subTest(weights=weights):
                plan = plan_cooperative(
                    self.grid,
                    weights=weights,
                    use_resolver=True,
                )

                self.assert_valid_plan(self.grid, plan)
                self.assertTrue(plan.decision_log)

    def test_resolver_log_fields(self):
        """集成后决策日志必须符合统一接口。"""
        plan = plan_cooperative(
            self.grid,
            weights=DUAL_W1,
            use_resolver=True,
        )

        expected_fields = {
            "time",
            "with_robot",
            "position",
            "wait_option_cost",
            "detour_option_cost",
            "chosen",
            "reason",
        }

        self.assertTrue(plan.decision_log)

        for log in plan.decision_log:
            self.assertEqual(set(log), expected_fields)
            self.assertIn(log["chosen"], ("wait", "detour"))
            self.assertIsInstance(log["time"], int)
            self.assertIsInstance(log["with_robot"], int)
            self.assertIsInstance(log["position"], tuple)
            self.assertIsInstance(log["wait_option_cost"], float)
            self.assertIsInstance(log["detour_option_cost"], float)
            self.assertIsInstance(log["reason"], str)
            self.assertTrue(log["reason"])

    def test_resolver_crossroad_wait(self):
        """十字路口短暂冲突应选择等待。"""
        plan = plan_cooperative(
            self.grid,
            weights=DUAL_W1,
            use_resolver=True,
        )

        self.assert_valid_plan(self.grid, plan)

        log = plan.decision_log[0]

        self.assertEqual(log["chosen"], "wait")
        self.assertEqual(log["time"], 1)
        self.assertEqual(log["position"], (1, 1))
        self.assertEqual(log["with_robot"], 0)
        self.assertEqual(plan.wait_steps[1], 1)
        self.assertEqual(plan.makespan, 3)

        self.assertLessEqual(
            log["wait_option_cost"],
            log["detour_option_cost"],
        )

    def test_resolver_narrow_detour(self):
        """无法仅靠等待避让时必须选择绕路。"""
        grid = GridMap(
            width=5,
            height=2,
            obstacles=set(),
            starts={0: (0, 0), 1: (3, 0)},
            goals={0: (4, 0), 1: (1, 0)},
            scene_type="narrow",
        )

        plan = plan_cooperative(
            grid,
            weights=DUAL_W1,
            use_resolver=True,
        )

        self.assert_valid_plan(grid, plan)
        self.assertTrue(plan.decision_log)

        log = plan.decision_log[0]

        self.assertEqual(log["chosen"], "detour")
        self.assertTrue(any(y == 1 for x, y in plan.paths[1]))

        self.assertLess(
            log["detour_option_cost"],
            log["wait_option_cost"],
        )

    def test_resolver_custom_priority(self):
        """决策器必须遵守自定义优先级。"""
        plan = plan_cooperative(
            self.grid,
            weights=DUAL_W1,
            priority=[1, 0],
            use_resolver=True,
        )

        self.assert_valid_plan(self.grid, plan)
        self.assertEqual(list(plan.paths), [1, 0])
        self.assertEqual(plan.wait_steps[1], 0)
        self.assertEqual(plan.wait_steps[0], 1)
        self.assertEqual(plan.decision_log[0]["with_robot"], 1)

    def test_resolver_reproducible(self):
        """相同权重与地图必须产生相同结果。"""
        original = deepcopy(self.grid)

        first = plan_cooperative(
            self.grid,
            weights=DUAL_W2,
            use_resolver=True,
        )

        second = plan_cooperative(
            self.grid,
            weights=DUAL_W2,
            use_resolver=True,
        )

        self.assertEqual(first, second)
        self.assertEqual(self.grid, original)

    def test_resolver_no_conflict_no_log(self):
        """互不干扰的机器人不应产生虚假决策。"""
        grid = GridMap(
            width=5,
            height=3,
            obstacles=set(),
            starts={0: (0, 0), 1: (0, 2)},
            goals={0: (4, 0), 1: (4, 2)},
            scene_type="warehouse",
        )

        plan = plan_cooperative(
            grid,
            weights=DUAL_W1,
            use_resolver=True,
        )

        self.assert_valid_plan(grid, plan)
        self.assertEqual(plan.decision_log, [])
        self.assertEqual(plan.makespan, 4)
        self.assertEqual(plan.wait_steps, {0: 0, 1: 0})

    def test_resolver_failure_reports_scene_and_robot(self):
        """两种避让方式均失败时必须报告场景和车辆。"""
        grid = GridMap(
            width=5,
            height=1,
            obstacles=set(),
            starts={0: (0, 0), 1: (3, 0)},
            goals={0: (4, 0), 1: (1, 0)},
            scene_type="narrow",
        )

        with self.assertRaisesRegex(
            RuntimeError,
            r"scene narrow, robot 1",
        ):
            plan_cooperative(
                grid,
                weights=DUAL_W1,
                use_resolver=True,
            )

if __name__ == "__main__":
    unittest.main()