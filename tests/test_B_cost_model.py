"""B 模块：双目标代价模型自动化测试。"""

import unittest

from cost_model import (
    CostWeights,
    PURE_TIME,
    DUAL_W1,
    DUAL_W2,
    WEIGHT_CONFIGS,
    get_direction,
    step_cost,
    path_stats,
    path_cost,
    total_cost,
)

class TestCostModel(unittest.TestCase):

    def setUp(self):
        """准备一条包含移动、等待和转弯的测试路径。"""
        self.path = [
            (0, 0),
            (1, 0),
            (2, 0),
            (2, 0),
            (2, 0),
            (2, 1),
        ]

    def test_default_weights(self):
        """默认权重应当等价于纯时间模型。"""
        weights = CostWeights()

        self.assertEqual(weights.w_time, 1.0)
        self.assertEqual(weights.w_turn, 0.0)
        self.assertEqual(weights.w_wait, 0.0)
        self.assertEqual(weights.w_startstop, 0.0)
        self.assertEqual(weights, PURE_TIME)

    def test_weight_configs(self):
        """检查三组固定实验权重是否符合小组约定。"""
        self.assertEqual(
            WEIGHT_CONFIGS["pure_time"],
            CostWeights(1.0, 0.0, 0.0, 0.0),
        )

        self.assertEqual(
            WEIGHT_CONFIGS["dual_w1"],
            CostWeights(1.0, 0.3, 0.2, 0.1),
        )

        self.assertEqual(
            WEIGHT_CONFIGS["dual_w2"],
            CostWeights(1.0, 0.8, 0.5, 0.3),
        )

    def test_straight_path(self):
        """直线路径不产生转弯、等待和启停。"""
        path = [(0, 0), (1, 0), (2, 0), (3, 0)]

        stats = path_stats(path)

        self.assertEqual(stats.arrival_time, 3)
        self.assertEqual(stats.turn_count, 0)
        self.assertEqual(stats.wait_steps, 0)
        self.assertEqual(stats.startstop_count, 0)

    def test_single_position(self):
        """只有一个位置的路径到达时间为零。"""
        path = [(0, 0)]

        stats = path_stats(path)

        self.assertEqual(stats.arrival_time, 0)
        self.assertEqual(stats.turn_count, 0)
        self.assertEqual(stats.wait_steps, 0)
        self.assertEqual(stats.startstop_count, 0)

        self.assertAlmostEqual(
            path_cost(path, DUAL_W1), 0.0
        )

    def test_turn_count(self):
        """方向连续变化时正确统计转弯次数。"""
        path = [
            (0, 0),
            (1, 0),
            (1, 1),
            (2, 1),
            (2, 2),
        ]

        stats = path_stats(path)

        self.assertEqual(stats.turn_count, 3)

    def test_reverse_direction(self):
        """掉头也属于移动方向改变。"""
        path = [(0, 0), (1, 0), (0, 0)]

        stats = path_stats(path)

        self.assertEqual(stats.turn_count, 1)

    def test_wait_steps(self):
        """连续等待需要逐步计数。"""
        stats = path_stats(self.path)

        self.assertEqual(stats.wait_steps, 2)

    def test_wait_preserves_direction(self):
        """等待不能清除上一次实际移动方向。"""
        path = [
            (0, 0),
            (1, 0),
            (1, 0),
            (1, 0),
            (1, 1),
        ]

        stats = path_stats(path)

        self.assertEqual(stats.turn_count, 1)
        self.assertEqual(stats.wait_steps, 2)

    def test_wait_then_same_direction(self):
        """等待后继续沿原方向移动不算转弯。"""
        path = [
            (0, 0),
            (1, 0),
            (1, 0),
            (2, 0),
        ]

        stats = path_stats(path)

        self.assertEqual(stats.turn_count, 0)

    def test_startstop_count(self):
        """M,M,W,W,M 的启停次数应该为 2。"""
        stats = path_stats(self.path)

        self.assertEqual(stats.startstop_count, 2)

    def test_initial_wait(self):
        """起点等待后开始移动，应记录一次动作切换。"""
        path = [
            (0, 0),
            (0, 0),
            (1, 0),
        ]

        stats = path_stats(path)

        self.assertEqual(stats.wait_steps, 1)
        self.assertEqual(stats.startstop_count, 1)
        self.assertEqual(stats.turn_count, 0)

    def test_pure_time_cost(self):
        """纯时间代价只考虑到达时间。"""
        self.assertAlmostEqual(
            path_cost(self.path, PURE_TIME), 5.0
        )

        self.assertAlmostEqual(
            path_cost(self.path), 5.0
        )

    def test_dual_w1_cost(self):
        """检查第一组双目标权重计算结果。"""
        self.assertAlmostEqual(
            path_cost(self.path, DUAL_W1), 5.9
        )

    def test_dual_w2_cost(self):
        """检查第二组双目标权重计算结果。"""
        self.assertAlmostEqual(
            path_cost(self.path, DUAL_W2), 7.4
        )

    def test_step_cost_consistency(self):
        """逐步累加代价必须等于整条路径的总代价。"""
        for name, weights in WEIGHT_CONFIGS.items():
            with self.subTest(config=name):
                accumulated_cost = 0.0

                last_direction = None
                last_was_wait = None

                for start, goal in zip(
                    self.path, self.path[1:]
                ):
                    accumulated_cost += step_cost(
                        start=start,
                        goal=goal,
                        last_direction=last_direction,
                        last_was_wait=last_was_wait,
                        weights=weights,
                    )

                    direction = get_direction(start, goal)
                    is_wait = direction == (0, 0)

                    if not is_wait:
                        last_direction = direction

                    last_was_wait = is_wait

                self.assertAlmostEqual(
                    accumulated_cost,
                    path_cost(self.path, weights),
                )

    def test_total_cost(self):
        """多机器人总代价等于各机器人路径代价之和。"""
        paths = {
            0: self.path,
            1: [(0, 1), (1, 1), (2, 1)],
        }

        self.assertAlmostEqual(
            total_cost(paths, PURE_TIME), 7.0
        )

        self.assertAlmostEqual(
            total_cost(paths, DUAL_W1), 7.9
        )

        self.assertAlmostEqual(
            total_cost(paths, DUAL_W2), 9.4
        )

    def test_empty_path(self):
        """空路径应当抛出异常。"""
        with self.assertRaises(ValueError):
            path_stats([])

        with self.assertRaises(ValueError):
            path_cost([])

    def test_invalid_move(self):
        """非法移动不允许参与路径代价计算。"""
        with self.assertRaises(ValueError):
            get_direction((0, 0), (1, 1))

        with self.assertRaises(ValueError):
            get_direction((0, 0), (2, 0))

    def test_dual_objective_preference(self):
        """双目标模型应能在等时路径中偏好更平稳的路径。"""
        smooth_path = [
            (0, 0),
            (1, 0),
            (2, 0),
            (2, 1),
            (2, 2),
        ]

        zigzag_path = [
            (0, 0),
            (1, 0),
            (1, 1),
            (2, 1),
            (2, 2),
        ]

        # 两条路径的到达时间相同。
        self.assertAlmostEqual(
            path_cost(smooth_path, PURE_TIME),
            path_cost(zigzag_path, PURE_TIME),
        )

        # 双目标模型应该更偏好转弯少的路径。
        self.assertLess(
            path_cost(smooth_path, DUAL_W1),
            path_cost(zigzag_path, DUAL_W1),
        )

        self.assertLess(
            path_cost(smooth_path, DUAL_W2),
            path_cost(zigzag_path, DUAL_W2),
        )

if __name__ == "__main__":
    unittest.main()