"""项目统一运行入口（当前为 mock 骨架）。

用途：按数据流串联地图加载、协同规划、冲突检测、批量评测和可视化；
当前只使用模拟地图与模拟路径，运行后输出 pipeline mock OK 用于自检。
"""

from interfaces import GridMap, PlanResult, ConflictEvent, EvalRow


def mock_map():
    return GridMap(
        width=5, height=5,
        obstacles={(2, 2)},
        starts={0: (0, 0), 1: (4, 4)},
        goals={0: (4, 0), 1: (0, 4)},
        scene_type="crossroad"
    )


def mock_plan(m: GridMap):
    paths = {
        0: [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)],
        1: [(4, 4), (3, 4), (2, 4), (1, 4), (0, 4)],
    }
    makespan = max(len(path) - 1 for path in paths.values())
    return PlanResult(paths=paths, makespan=makespan, wait_steps={0: 0, 1: 0}, turn_count={0: 0, 1: 0})


if __name__ == "__main__":
    m = mock_map()
    p = mock_plan(m)
    print("scene:", m.scene_type)
    print("makespan:", p.makespan)
    print("pipeline mock OK")
