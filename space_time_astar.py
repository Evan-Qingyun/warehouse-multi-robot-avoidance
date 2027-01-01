"""单机器人 Space-Time A* 搜索。

状态包含：
    位置、时间、上一次实际移动方向、上一步是否等待。

搜索同时考虑：
    - 静态障碍物
    - 时空预约表
    - 顶点冲突
    - 迎面对换边冲突
    - 原地等待
    - 时间、转弯、等待和启停代价
"""

from __future__ import annotations

import heapq
from itertools import count
from math import inf

from interfaces import GridMap
from reservation_table import Position, ReservationTable
from cost_model import CostWeights, PURE_TIME, get_direction, step_cost

# 动作顺序固定，保证相同输入下结果可复现。
# 等待放在第一位，其他动作按固定顺序展开。
_ACTIONS: tuple[tuple[int, int], ...] = (
    (0, 0),   # wait
    (1, 0),   # right
    (-1, 0),  # left
    (0, 1),   # down
    (0, -1),  # up
)

Direction = tuple[int, int]
State = tuple[
    Position,
    int,
    Direction | None,
    bool | None,
]

def _manhattan(start: Position, goal: Position) -> int:
    """计算四邻域地图中的曼哈顿距离。"""
    return abs(start[0] - goal[0]) + abs(start[1] - goal[1])

def _heuristic(
    position: Position,
    goal: Position,
    weights: CostWeights,
) -> float:
    """计算 A* 启发式下界。

    使用时间权重乘以当前位置到终点的曼哈顿距离。
    在四邻域移动且各项附加代价非负的条件下，
    该启发式不会高估实际最小剩余代价，
    因而满足 A* 的可采纳性要求。
    """
    return weights.w_time * _manhattan(position, goal)

def _make_position(
    position: Position,
    action: tuple[int, int],
) -> Position:
    """根据动作得到下一位置。"""
    return (
        position[0] + action[0],
        position[1] + action[1],
    )

def _reconstruct_path(
    parents: dict[State, State | None],
    goal_state: State,
) -> list[Position]:
    """根据父节点映射回溯完整路径。"""
    reversed_positions: list[Position] = []
    current: State | None = goal_state

    while current is not None:
        position, _, _, _ = current
        reversed_positions.append(position)
        current = parents[current]

    reversed_positions.reverse()
    return reversed_positions

def plan_single_robot(
    grid: GridMap,
    robot_id: int,
    reservations: ReservationTable,
    weights: CostWeights | None = None,
    max_time: int | None = None,
) -> list[Position]:
    """为单台机器人规划一条合法的时空路径。

    参数：
        grid:
            包含 width、height、obstacles、starts 和 goals 的 GridMap。
        robot_id:
            当前规划的机器人编号。
        reservations:
            已经写入高优先级机器人路径的预约表。
        weights:
            代价权重。默认为纯时间代价。
        max_time:
            最大允许搜索时刻。超过该时刻仍未到达则搜索失败。

    返回：
        从起点到终点的坐标路径。
        path[t] 表示机器人在时刻 t 的位置。

    异常：
        KeyError:
            robot_id 不存在于 starts 或 goals。
        RuntimeError:
            在 max_time 内找不到合法路径。
    """
    if weights is None:
        weights = PURE_TIME

    if robot_id not in grid.starts:
        raise KeyError(f"robot {robot_id} has no start position")

    if robot_id not in grid.goals:
        raise KeyError(f"robot {robot_id} has no goal position")

    start = tuple(grid.starts[robot_id])
    goal = tuple(grid.goals[robot_id])

    # 让预约表拥有与 GridMap 一致的地图约束。
    # 如果预约表已经带有地图信息，则不覆盖它。
    if reservations.width is None:
        reservations.width = int(grid.width)

    if reservations.height is None:
        reservations.height = int(grid.height)

    if not reservations.obstacles:
        reservations.obstacles = set(grid.obstacles)

    # 检查起点和终点是否合法。
    if not reservations._position_is_valid(start):
        raise RuntimeError(
            f"robot {robot_id} has invalid start position {start}"
        )

    if not reservations._position_is_valid(goal):
        raise RuntimeError(
            f"robot {robot_id} has invalid goal position {goal}"
        )

    # 起点在 t=0 必须没有被其他机器人预约。
    if not reservations.is_vertex_free(start, 0):
        owner = reservations.get_vertex_owner(start, 0)
        raise RuntimeError(
            f"robot {robot_id} start {start} is reserved at time 0 "
            f"by robot {owner}"
        )

    if max_time is None:
        max_time = max(
            50,
            grid.width * grid.height * (len(grid.starts) + 1),
        )

    if max_time < 0:
        raise ValueError("max_time must be non-negative")

    # 起点就是终点时无需执行动作。
    if start == goal:
        return [start]

    # 初始状态没有上一方向，也没有上一动作。
    start_state: State = (start, 0, None, None)

    # (f_score, tie_breaker, g_score, state)
    open_heap: list[tuple[float, int, float, State]] = []
    tie_counter = count()

    start_h = _heuristic(start, goal, weights)
    heapq.heappush(
        open_heap,
        (start_h, next(tie_counter), 0.0, start_state),
    )

    best_g: dict[State, float] = {
        start_state: 0.0,
    }

    parents: dict[State, State | None] = {
        start_state: None,
    }

    while open_heap:
        _, _, current_g, current = heapq.heappop(open_heap)

        # 忽略已经被更低代价路径更新过的旧队列项。
        known_g = best_g.get(current, inf)
        if current_g > known_g + 1e-12:
            continue

        position, time, last_direction, last_was_wait = current

        if position == goal:
            return _reconstruct_path(parents, current)

        if time >= max_time:
            continue

        next_time = time + 1

        for action in _ACTIONS:
            next_position = _make_position(position, action)

            # 先检查预约表，包括：
            # 目标顶点、反向边、当前顶点和同向边。
            if not reservations.is_move_allowed(
                position,
                next_position,
                time,
            ):
                continue

            try:
                direction = get_direction(
                    position,
                    next_position,
                )
            except ValueError:
                # 理论上不会发生，因为 _ACTIONS 只有五个合法动作。
                continue

            is_wait = direction == (0, 0)

            marginal_cost = step_cost(
                start=position,
                goal=next_position,
                last_direction=last_direction,
                last_was_wait=last_was_wait,
                weights=weights,
            )

            next_g = current_g + marginal_cost

            next_state: State = (
                next_position,
                next_time,
                # 等待不改变上一次实际移动方向。
                last_direction if is_wait else direction,
                is_wait,
            )

            old_g = best_g.get(next_state, inf)
            if next_g >= old_g - 1e-12:
                continue

            best_g[next_state] = next_g
            parents[next_state] = current

            next_f = next_g + _heuristic(
                next_position,
                goal,
                weights,
            )

            heapq.heappush(
                open_heap,
                (
                    next_f,
                    next(tie_counter),
                    next_g,
                    next_state,
                ),
            )

    raise RuntimeError(
        f"robot {robot_id} cannot find a path from "
        f"{start} to {goal} within max_time={max_time}"
    )

if __name__ == "__main__":
    # 基础自检：无障碍空地图上的最短路径。
    test_grid = GridMap(
        width=5,
        height=5,
        obstacles=set(),
        starts={0: (0, 0)},
        goals={0: (2, 0)},
        scene_type="self-check",
    )

    test_table = ReservationTable(test_grid)

    test_path = plan_single_robot(
        grid=test_grid,
        robot_id=0,
        reservations=test_table,
        weights=PURE_TIME,
    )

    assert test_path[0] == (0, 0)
    assert test_path[-1] == (2, 0)
    assert len(test_path) == 3

    for current, following in zip(
        test_path,
        test_path[1:],
    ):
        assert abs(
            current[0] - following[0]
        ) + abs(
            current[1] - following[1]
        ) == 1

    # 预约一条中间路径，验证搜索能够绕开预约。
    blocked_grid = GridMap(
        width=5,
        height=3,
        obstacles=set(),
        starts={0: (0, 1), 1: (4, 1)},
        goals={0: (4, 1), 1: (0, 1)},
        scene_type="self-check",
    )

    blocked_table = ReservationTable(blocked_grid)

    path0 = plan_single_robot(
        grid=blocked_grid,
        robot_id=0,
        reservations=blocked_table,
        weights=PURE_TIME,
    )
    blocked_table.reserve_path(path0, robot_id=0)

    path1 = plan_single_robot(
        grid=blocked_grid,
        robot_id=1,
        reservations=blocked_table,
        weights=PURE_TIME,
        max_time=50,
    )

    assert path1[0] == (4, 1)
    assert path1[-1] == (0, 1)

    # 预约表中不允许路径1与路径0产生顶点或反向边冲突。
    # 检查机器人1与机器人0不存在顶点冲突。
    for time, position in enumerate(path1):
        assert blocked_table.get_vertex_owner(
            position,
            time,
        ) is None, (
            f"vertex conflict at {position}, time {time}"
        )

    # 检查机器人1与机器人0不存在迎面对换边冲突。
    for time, (start, goal) in enumerate(
        zip(path1, path1[1:])
    ):
        assert blocked_table.get_edge_owner(
            goal,
            start,
            time,
        ) is None, (
            f"reverse edge conflict: "
            f"{start}->{goal}, time {time}"
        )

    print("space_time_astar self-check OK")