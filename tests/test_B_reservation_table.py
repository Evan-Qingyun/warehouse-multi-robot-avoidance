"""B 模块：时空预约表自动化测试。"""

import unittest

from reservation_table import ReservationTable

class TestReservationTable(unittest.TestCase):

    def setUp(self):
        """每个测试开始前创建一张新的预约表。"""
        self.table = ReservationTable(
            width=5,
            height=5,
            obstacles={(3, 3)},
        )

    def test_vertex_conflict(self):
        """同一时刻不能占用同一个格子。"""
        self.table.reserve_path([(0, 0), (1, 0)], 0)

        self.assertFalse(
            self.table.is_move_allowed((1, 1), (1, 0), 0, 1)
        )

    def test_edge_conflict(self):
        """禁止两辆机器人迎面对换位置。"""
        self.table.reserve_path([(0, 0), (1, 0)], 0)

        self.assertFalse(
            self.table.is_move_allowed((1, 0), (0, 0), 0, 1)
        )

    def test_following_allowed(self):
        """前车离开后，后车可以进入其原来的格子。"""
        self.table.reserve_path([(1, 0), (2, 0)], 0)

        self.assertTrue(
            self.table.is_move_allowed((0, 0), (1, 0), 0, 1)
        )

    def test_wait_allowed(self):
        """空闲位置允许原地等待。"""
        self.assertTrue(
            self.table.is_move_allowed((2, 2), (2, 2), 0, 1)
        )

    def test_wait_conflict(self):
        """机器人等待期间，其他机器人不能进入该位置。"""
        self.table.reserve_path([(1, 0), (1, 0)], 0)

        self.assertFalse(
            self.table.is_move_allowed((0, 0), (1, 0), 0, 1)
        )

    def test_goal_released(self):
        """到达终点后离场，后续时刻不再占用终点。"""
        self.table.reserve_path([(0, 0), (1, 0)], 0)

        self.assertFalse(self.table.is_vertex_free((1, 0), 1))
        self.assertTrue(self.table.is_vertex_free((1, 0), 2))

    def test_obstacle(self):
        """机器人不能进入障碍物。"""
        self.assertFalse(
            self.table.is_move_allowed((3, 2), (3, 3), 0)
        )

    def test_out_of_bounds(self):
        """机器人不能超出地图边界。"""
        self.assertFalse(
            self.table.is_move_allowed((0, 0), (-1, 0), 0)
        )

    def test_diagonal_move(self):
        """禁止斜向移动。"""
        self.assertFalse(
            self.table.is_move_allowed((0, 0), (1, 1), 0)
        )

    def test_jump_move(self):
        """禁止一步跨越多个格子。"""
        self.assertFalse(
            self.table.is_move_allowed((0, 0), (2, 0), 0)
        )

    def test_empty_path(self):
        """禁止预约空路径。"""
        with self.assertRaises(ValueError):
            self.table.reserve_path([], 0)

    def test_failed_reservation_is_atomic(self):
        """预约失败后不能残留部分路径。"""
        self.table.reserve_path([(0, 0), (1, 0)], 0)

        with self.assertRaises(ValueError):
            self.table.reserve_path([(1, 1), (1, 0)], 1)

        self.assertTrue(self.table.is_vertex_free((1, 1), 0))
        self.assertEqual(self.table.get_vertex_owner((1, 0), 1), 0)

    def test_clear(self):
        """清空预约表后，原来的预约应全部释放。"""
        self.table.reserve_path([(0, 0), (1, 0)], 0)
        self.table.clear()

        self.assertEqual(len(self.table.vertex), 0)
        self.assertEqual(len(self.table.edge), 0)

if __name__ == "__main__":
    unittest.main()