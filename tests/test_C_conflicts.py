"""C 的冲突检测器单元测试（只依赖标准库和项目 interfaces）。"""

import unittest

from conflict_detector import count_conflict_types, detect_conflicts, is_conflict_free
from interfaces import ConflictEvent


class ConflictDetectorTests(unittest.TestCase):
    def test_empty_mapping_and_single_robot_have_no_conflicts(self):
        self.assertEqual(detect_conflicts({}), [])
        self.assertEqual(detect_conflicts({0: [(0, 0), (1, 0)]}), [])
        self.assertEqual(detect_conflicts({0: []}), [])
        self.assertTrue(is_conflict_free({0: [(0, 0), (1, 0)]}))

    def test_vertex_conflict_at_same_time(self):
        paths = {0: [(0, 0), (1, 0)], 1: [(0, 1), (1, 0)]}
        self.assertEqual(
            detect_conflicts(paths),
            [
                ConflictEvent(
                    time=1, robots=(0, 1), type="vertex", position=(1, 0)
                )
            ],
        )

    def test_edge_swap_conflict_at_start_time(self):
        paths = {0: [(0, 0), (1, 0)], 1: [(1, 0), (0, 0)]}
        events = detect_conflicts(paths)
        self.assertEqual(
            events,
            [
                ConflictEvent(
                    time=0, robots=(0, 1), type="edge", position=(0, 0)
                )
            ],
        )

    def test_waiting_robot_collision_reports_vertex(self):
        paths = {0: [(0, 0), (0, 0)], 1: [(1, 0), (0, 0)]}
        events = detect_conflicts(paths)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0].type, "vertex")
        self.assertEqual(events[0].time, 1)
        self.assertEqual(events[0].robots, (0, 1))

    def test_following_same_direction_is_not_edge_conflict(self):
        paths = {
            0: [(0, 0), (1, 0), (2, 0)],
            1: [(1, 0), (2, 0), (3, 0)],
        }
        self.assertEqual(detect_conflicts(paths), [])

    def test_different_lengths_use_each_robots_own_end(self):
        paths = {0: [(0, 0), (1, 0)], 1: [(2, 0), (1, 0), (1, 0)]}
        events = detect_conflicts(paths)
        # t=1 两车在 (1,0) 顶点冲突；0 号路径在 t=1 后结束，t=2 不再参与。
        self.assertEqual(len(events), 1)
        self.assertEqual((events[0].time, events[0].type), (1, "vertex"))
        self.assertEqual(events[0].position, (1, 0))

    def test_three_robots_same_vertex_produce_three_pair_events(self):
        paths = {
            0: [(0, 0), (1, 0)],
            1: [(2, 0), (1, 0)],
            2: [(1, 1), (1, 0)],
        }
        events = detect_conflicts(paths)
        self.assertEqual(len(events), 3)
        self.assertTrue(all(event.type == "vertex" and event.time == 1 for event in events))
        self.assertEqual(
            [event.robots for event in events], [(0, 1), (0, 2), (1, 2)]
        )

    def test_stationary_same_cell_does_not_add_spurious_edge(self):
        paths = {
            0: [(0, 0), (0, 0), (0, 0)],
            1: [(0, 0), (0, 0), (0, 0)],
        }
        events = detect_conflicts(paths)
        self.assertEqual([event.time for event in events], [0, 1, 2])
        self.assertTrue(all(event.type == "vertex" for event in events))

    def test_count_conflict_types_for_failure_attribution(self):
        paths = {
            0: [(0, 0), (1, 0), (2, 0), (2, 0)],
            1: [(1, 0), (0, 0), (1, 0), (2, 0)],
        }
        events = detect_conflicts(paths)
        self.assertEqual([event.type for event in events], ["edge", "vertex"])
        self.assertEqual(count_conflict_types(events), {"vertex": 1, "edge": 1})
        self.assertFalse(is_conflict_free(paths))

    def test_events_are_sorted_by_time_robots_type(self):
        paths = {
            0: [(0, 0), (1, 0), (1, 0)],
            1: [(0, 0), (1, 0), (1, 0)],
            2: [(1, 0), (1, 0), (1, 0)],
        }
        events = detect_conflicts(paths)
        keys = [(event.time, event.robots, event.type) for event in events]
        self.assertEqual(keys, sorted(keys))


if __name__ == "__main__":
    unittest.main()
