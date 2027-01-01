"""Space-Time A* 自动化测试。"""

import unittest

from interfaces import GridMap
from reservation_table import ReservationTable
from cost_model import PURE_TIME, DUAL_W1
from space_time_astar import plan_single_robot

class TestSpaceTimeAStar(unittest.TestCase):

    def make_grid(
        self,
        width=5,
        height=5,
        obstacles=None,
        starts=None,
        goals=None,
        scene_type="test",
    ):
        """创建测试地图。"""
        return GridMap(
            width=width,
            height=height,
            obstacles=set(obstacles or set()),
            starts=starts or {0: (0, 0)},
            goals=goals or {0: (4, 0)},
            scene_type=scene_type,
        )

    @staticmethod
    def assert_valid_path(grid, path, robot_id):
        """检查路径的基本合法性。"""
        assert path, "path must not be empty"

        start = grid.starts[robot_id]
        goal = grid.goals[robot_id]

        assert path[0] == start
        assert path[-1] == goal

        for position in path:
            assert 0 <= position[0] < grid.width
            assert 0 <= position[1] < grid.height
            assert position not in grid.obstacles

        for current, following in zip(path, path[1:]):
            distance = (
                abs(current[0] - following[0])
                + abs(current[1] - following[1])
            )

            assert distance in (0, 1)

    def test_empty_map_shortest_path(self):
        """空地图上应找到最短路径。"""
        grid = self.make_grid(
            width=5,
            height=5,
            starts={0: (0, 0)},
            goals={0: (4, 0)},
        )
        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=PURE_TIME,
        )

        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (4, 0))
        self.assertEqual(len(path), 5)

        self.assert_valid_path(grid, path, 0)

    def test_start_equals_goal(self):
        """起点和终点相同时应立即返回。"""
        grid = self.make_grid(
            width=3,
            height=3,
            starts={0: (1, 1)},
            goals={0: (1, 1)},
        )
        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
        )

        self.assertEqual(path, [(1, 1)])

    def test_wait_for_reserved_robot(self):
        """遇到短暂预约阻塞时应能够原地等待。"""
        grid = self.make_grid(
            width=3,
            height=1,
            starts={
                0: (1, 0),
                1: (0, 0),
            },
            goals={
                0: (2, 0),
                1: (2, 0),
            },
            scene_type="narrow",
        )

        table = ReservationTable(grid)

        # 机器人 0 在 (1,0) 等待一拍后继续前进，
        # 给机器人 1 制造一个必须等待的短暂阻塞。
        path0 = [
            (1, 0),
            (1, 0),
            (2, 0),
        ]
        table.reserve_path(path0, robot_id=0)

        path1 = plan_single_robot(
            grid,
            robot_id=1,
            reservations=table,
            weights=PURE_TIME,
            max_time=20,
        )

        self.assert_valid_path(grid, path1, 1)

        # 机器人 1 的第一步必须等待，因为 (1,0) 在时刻 1 被占用。
        self.assertEqual(path1[0], (0, 0))
        self.assertEqual(path1[1], (0, 0))

        wait_count = sum(
            current == following
            for current, following in zip(path1, path1[1:])
        )
        self.assertGreaterEqual(wait_count, 1)

        # 检查机器人 1 的路径没有占用机器人 0 的顶点。
        for time, position in enumerate(path1):
            owner = table.get_vertex_owner(position, time)
            self.assertNotEqual(owner, 0)

            if owner == 0:
                self.fail(
                    f"robot 1 conflicts with robot 0 at "
                    f"{position}, time {time}"
                )

        # 在一维窄通道中，机器人1必须等待或延迟通过。
        self.assertGreater(len(path1), 3)

        wait_count = sum(
            current == following
            for current, following in zip(path1, path1[1:])
        )
        self.assertGreaterEqual(wait_count, 1)

    def test_avoids_static_obstacle(self):
        """遇到障碍物时应绕路。"""
        grid = self.make_grid(
            width=5,
            height=3,
            obstacles={
                (1, 1),
                (2, 1),
                (3, 1),
            },
            starts={0: (0, 1)},
            goals={0: (4, 1)},
        )
        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=PURE_TIME,
        )

        self.assert_valid_path(grid, path, 0)

        self.assertTrue(
            any(position[1] != 1 for position in path)
        )

    def test_rejects_reserved_vertex(self):
        """目标顶点被预约时不能直接进入。"""
        grid = self.make_grid(
            width=3,
            height=3,
            starts={
                0: (1, 0),
                1: (0, 1),
            },
            goals={
                0: (1, 2),
                1: (2, 1),
            },
            scene_type="cross",
        )

        table = ReservationTable(grid)

        # 机器人0从上向下通过十字路口。
        # 在 t=1 时占用中心位置 (1,1)。
        path0 = [
            (1, 0),
            (1, 1),
            (1, 2),
        ]

        table.reserve_path(path0, robot_id=0)

        # 确认中心顶点在 t=1 已被机器人0预约。
        self.assertEqual(
            table.get_vertex_owner((1, 1), 1),
            0,
        )

        # 机器人1从左向右通过十字路口。
        path1 = plan_single_robot(
            grid,
            robot_id=1,
            reservations=table,
            weights=PURE_TIME,
            max_time=20,
        )

        # 检查路径的基本合法性。
        self.assert_valid_path(grid, path1, 1)

        # t=1 时不能进入已被机器人0预约的中心顶点。
        self.assertNotEqual(path1[1], (1, 1))

        # 纯时间代价下，等待一步后通过是最短可行路径。
        self.assertEqual(len(path1), 4)

        # 检查整条路径不存在顶点冲突。
        for time, position in enumerate(path1):
            self.assertIsNone(
                table.get_vertex_owner(position, time),
                msg=(
                    f"vertex conflict at {position}, "
                    f"time {time}"
                ),
            )

        # 检查整条路径不存在反向边冲突。
        for time, (start, goal) in enumerate(
            zip(path1, path1[1:])
        ):
            self.assertIsNone(
                table.get_edge_owner(goal, start, time),
                msg=(
                    f"reverse edge conflict: "
                    f"{start}->{goal}, time {time}"
                ),
            )

        # 最终路径应能够成功写入预约表。
        table.reserve_path(path1, robot_id=1)


    def test_rejects_reserved_start(self):
        """起点在 t=0 被其他机器人占用时应拒绝规划。"""
        grid = self.make_grid(
            width=4,
            height=3,
            starts={
                0: (1, 0),
                1: (1, 0),
            },
            goals={
                0: (1, 2),
                1: (3, 0),
            },
        )

        table = ReservationTable(grid)

        table.reserve_path(
            [
                (1, 0),
                (1, 1),
                (1, 2),
            ],
            robot_id=0,
        )

        # 起点已经被机器人0占用。
        self.assertFalse(
            table.is_vertex_free((1, 0), 0)
        )

        # 此时必须明确拒绝规划，而不是返回冲突路径。
        with self.assertRaisesRegex(
            RuntimeError,
            r"reserved at time 0",
        ):
            plan_single_robot(
                grid,
                robot_id=1,
                reservations=table,
                weights=PURE_TIME,
                max_time=20,
            )

    def test_rejects_reverse_edge(self):
        """迎面对换时应避免反向边冲突。"""
        grid = self.make_grid(
            width=3,
            height=3,
            starts={0: (1, 1), 1: (0, 1)},
            goals={0: (0, 1), 1: (2, 1)},
        )
        table = ReservationTable(grid)

        table.reserve_path(
            [(1, 1), (0, 1)],
            robot_id=0,
        )

        path = plan_single_robot(
            grid,
            robot_id=1,
            reservations=table,
            weights=PURE_TIME,
            max_time=20,
        )

        self.assert_valid_path(grid, path, 1)

        # robot 1 不能在 t=0 执行 (0,1)->(1,1)，
        # 因为这会与 robot 0 的 (1,1)->(0,1) 迎面对换。
        if len(path) > 1:
            self.assertNotEqual(path[1], (1, 1))

    def test_dual_weights_return_legal_path(self):
        """双目标权重下仍应返回合法路径。"""
        grid = self.make_grid(
            width=6,
            height=4,
            obstacles={
                (2, 1),
                (2, 2),
                (3, 1),
                (3, 2),
            },
            starts={0: (0, 1)},
            goals={0: (5, 2)},
        )
        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=DUAL_W1,
        )

        self.assert_valid_path(grid, path, 0)

    def test_invalid_robot_id(self):
        """不存在的机器人编号应抛出 KeyError。"""
        grid = self.make_grid()
        table = ReservationTable(grid)

        with self.assertRaises(KeyError):
            plan_single_robot(
                grid,
                robot_id=99,
                reservations=table,
            )

    def test_no_path_with_time_limit(self):
        """时间上限内无法到达时应抛出 RuntimeError。"""
        grid = self.make_grid(
            width=3,
            height=1,
            starts={0: (0, 0)},
            goals={0: (2, 0)},
        )
        table = ReservationTable(grid)

        with self.assertRaises(RuntimeError):
            plan_single_robot(
                grid,
                robot_id=0,
                reservations=table,
                max_time=1,
            )

    def test_no_illegal_jump(self):
        """路径中不能出现跨格或斜向跳跃。"""
        grid = self.make_grid(
            width=5,
            height=5,
            starts={0: (0, 0)},
            goals={0: (4, 4)},
        )
        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=DUAL_W1,
        )

        self.assert_valid_path(grid, path, 0)

        for current, following in zip(path, path[1:]):
            distance = (
                abs(current[0] - following[0])
                + abs(current[1] - following[1])
            )
            self.assertIn(distance, (0, 1))

    def test_unreachable_goal(self):
        """静态障碍完全隔断地图时应明确搜索失败。"""
        grid = self.make_grid(
            width=3,
            height=3,
            obstacles={
                (1, 0),
                (1, 1),
                (1, 2),
            },
            starts={0: (0, 1)},
            goals={0: (2, 1)},
        )

        table = ReservationTable(grid)

        with self.assertRaisesRegex(
            RuntimeError,
            r"cannot find a path",
        ):
            plan_single_robot(
                grid,
                robot_id=0,
                reservations=table,
                weights=PURE_TIME,
                max_time=20,
            )

    def test_arrive_exactly_at_max_time(self):
        """恰好在 max_time 时刻到达终点应视为成功。"""
        grid = self.make_grid(
            width=5,
            height=1,
            starts={0: (0, 0)},
            goals={0: (4, 0)},
        )

        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=PURE_TIME,
            max_time=4,
        )

        self.assert_valid_path(grid, path, 0)

        self.assertEqual(len(path) - 1, 4)

        self.assertEqual(
            path,
            [
                (0, 0),
                (1, 0),
                (2, 0),
                (3, 0),
                (4, 0),
            ],
        )

    def test_planning_does_not_reserve_path(self):
        """单机器人搜索不应自动将结果写入预约表。"""
        grid = self.make_grid(
            width=4,
            height=3,
            starts={
                0: (0, 0),
                1: (0, 2),
            },
            goals={
                0: (3, 0),
                1: (3, 2),
            },
        )

        table = ReservationTable(grid)

        # 提前写入高优先级机器人的路径。
        path0 = [
            (0, 0),
            (1, 0),
            (2, 0),
            (3, 0),
        ]

        table.reserve_path(path0, robot_id=0)

        # 只执行搜索，不主动预约机器人1的路径。
        path1 = plan_single_robot(
            grid,
            robot_id=1,
            reservations=table,
            weights=PURE_TIME,
            max_time=20,
        )

        self.assert_valid_path(grid, path1, 1)

        # 已有机器人的顶点预约应保持不变。
        for time, position in enumerate(path0):
            self.assertEqual(
                table.get_vertex_owner(position, time),
                0,
            )

        # 已有机器人的边预约应保持不变。
        for time, (start, goal) in enumerate(
            zip(path0, path0[1:])
        ):
            self.assertEqual(
                table.get_edge_owner(start, goal, time),
                0,
            )

        # 新规划的路径不应被自动写入顶点预约表。
        for time, position in enumerate(path1):
            self.assertIsNone(
                table.get_vertex_owner(position, time)
            )

        # 新规划的路径不应被自动写入边预约表。
        for time, (start, goal) in enumerate(
            zip(path1, path1[1:])
        ):
            self.assertIsNone(
                table.get_edge_owner(start, goal, time)
            )

        # 只有调用 reserve_path 后才正式写入预约。
        table.reserve_path(path1, robot_id=1)

        for time, position in enumerate(path1):
            self.assertEqual(
                table.get_vertex_owner(position, time),
                1,
            )

    def test_planned_path_cost_matches_path_stats(self):
        """A* 返回路径的代价应与统一路径代价模型一致。"""
        from cost_model import path_cost, path_stats

        grid = self.make_grid(
            width=6,
            height=4,
            obstacles={
                (2, 0),
                (2, 1),
                (2, 2),
                (4, 1),
            },
            starts={0: (0, 1)},
            goals={0: (5, 1)},
        )

        table = ReservationTable(grid)

        path = plan_single_robot(
            grid,
            robot_id=0,
            reservations=table,
            weights=DUAL_W1,
            max_time=30,
        )

        self.assert_valid_path(grid, path, 0)

        stats = path_stats(path)
        calculated_cost = path_cost(path, DUAL_W1)

        expected_cost = (
            DUAL_W1.w_time * stats.arrival_time
            + DUAL_W1.w_turn * stats.turn_count
            + DUAL_W1.w_wait * stats.wait_steps
            + DUAL_W1.w_startstop * stats.startstop_count
        )

        self.assertAlmostEqual(
            calculated_cost,
            expected_cost,
        )

        # 路径至少应包含一次转向，确保测试不是完全退化的直线路径。
        self.assertGreaterEqual(stats.turn_count, 1)

if __name__ == "__main__":
    unittest.main()