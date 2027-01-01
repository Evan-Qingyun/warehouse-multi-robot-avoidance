"""仓储多机器人协同规划：等待与绕路冲突决策。

针对当前低优先级机器人：
1. 计算不考虑其他机器人时的参考路径。
2. 找出参考路径与已有预约的首次冲突。
3. 生成沿参考路线等待的候选路径。
4. 生成改变空间路线的绕路候选路径。
5. 按统一加权代价比较并记录决策。

不修改高优先级机器人的已有预约。
"""

from __future__ import annotations

from dataclasses import dataclass
from math import inf

from cost_model import CostWeights, PURE_TIME, path_cost
from interfaces import GridMap
from reservation_table import Position, ReservationTable
from space_time_astar import plan_single_robot

@dataclass(frozen=True)
class ConflictInfo:
    """参考路径上的首次潜在冲突。"""

    time: int
    with_robot: int
    position: Position
    conflict_type: str
    move_index: int

@dataclass
class ResolveResult:
    """一次冲突决策的返回结果。"""

    path: list[Position]
    decision_log: list[dict]

def find_first_conflict(
    path: list[Position],
    reservations: ReservationTable,
    robot_id: int,
) -> ConflictInfo | None:
    """查找参考路径与已有预约的首次冲突。

    顶点冲突记录共处时刻。
    边冲突记录交换开始时刻。
    """

    if not path:
        raise ValueError("path cannot be empty")

    for t, position in enumerate(path):
        owner = reservations.get_vertex_owner(position, t)

        if owner is not None and owner != robot_id:
            return ConflictInfo(
                time=t,
                with_robot=owner,
                position=position,
                conflict_type="vertex",
                move_index=max(0, t - 1),
            )

        if t + 1 >= len(path):
            continue

        next_position = path[t + 1]

        # 等待不属于迎面对换。
        if position == next_position:
            continue

        reverse_owner = reservations.get_edge_owner(
            next_position,
            position,
            t,
        )

        if (
            reverse_owner is not None
            and reverse_owner != robot_id
        ):
            # 按组内约定，边冲突位置取编号较小者
            # 在交换开始时刻的位置。
            conflict_position = (
                position
                if robot_id < reverse_owner
                else next_position
            )

            return ConflictInfo(
                time=t,
                with_robot=reverse_owner,
                position=conflict_position,
                conflict_type="edge",
                move_index=t,
            )

    return None

def is_path_available(
    path: list[Position],
    reservations: ReservationTable,
) -> bool:
    """检查整条路径是否满足已有预约约束。"""

    if not path:
        return False

    if not reservations.is_vertex_free(path[0], 0):
        return False

    for t, (start, goal) in enumerate(
        zip(path, path[1:])
    ):
        if not reservations.is_move_allowed(
            start,
            goal,
            t,
        ):
            return False

    return True

def generate_wait_candidate(
    reference_path: list[Position],
    reservations: ReservationTable,
    weights: CostWeights,
    max_time: int,
) -> list[Position] | None:
    """在保持参考空间路线不变的条件下寻找等待方案。

    使用动态规划搜索：
    - 原地等待；
    - 沿参考路线向前移动一格。

    状态包含参考路线下标以及上一步是否等待。
    时间由外层循环维护。
    """

    if not reference_path:
        return None

    if not reservations.is_vertex_free(reference_path[0], 0):
        return None

    from cost_model import get_direction, step_cost

    # 当前状态 -> (累计代价, 完整路径)
    states = {
        (0, None): (0.0, [reference_path[0]])
    }

    best_path = None
    best_cost = inf

    for time in range(max_time + 1):
        next_states = {}

        for (index, last_was_wait), (
            current_cost,
            current_path,
        ) in states.items():

            if index == len(reference_path) - 1:
                if current_cost < best_cost:
                    best_cost = current_cost
                    best_path = current_path

                continue

            if time >= max_time:
                continue

            if current_cost >= best_cost:
                continue

            position = reference_path[index]

            # 等待不会改变上一次实际移动方向。
            last_direction = (
                get_direction(
                    reference_path[index - 1],
                    reference_path[index],
                )
                if index > 0
                else None
            )

            # 先尝试前进，再尝试等待，保证结果可复现。
            for next_index in (index + 1, index):
                next_position = reference_path[next_index]

                if not reservations.is_move_allowed(
                    position,
                    next_position,
                    time,
                ):
                    continue

                is_wait = next_index == index

                cost = current_cost + step_cost(
                    start=position,
                    goal=next_position,
                    last_direction=last_direction,
                    last_was_wait=last_was_wait,
                    weights=weights,
                )

                state_key = (next_index, is_wait)

                old = next_states.get(state_key)

                if old is not None and cost >= old[0] - 1e-12:
                    continue

                next_states[state_key] = (
                    cost,
                    current_path + [next_position],
                )

        states = next_states

        if not states:
            break

    return best_path

class _DetourReservationTable(ReservationTable):
    """绕路候选使用的临时预约表。

    在原有预约约束之外，禁止使用参考路径上
    某一条指定的有向边，迫使机器人改变空间路线。

    不会修改原始预约表。
    """

    def __init__(
        self,
        grid: GridMap,
        original: ReservationTable,
        blocked_edge: tuple[Position, Position],
    ) -> None:

        super().__init__(grid)

        self.vertex = original.vertex.copy()
        self.edge = original.edge.copy()

        self.blocked_edge = blocked_edge

    def is_move_allowed(
        self,
        start: Position,
        goal: Position,
        t: int,
        robot_id: int | None = None,
    ) -> bool:

        if (start, goal) == self.blocked_edge:
            return False

        return super().is_move_allowed(
            start,
            goal,
            t,
            robot_id,
        )

def generate_detour_candidate(
    grid: GridMap,
    robot_id: int,
    reference_path: list[Position],
    conflict: ConflictInfo,
    reservations: ReservationTable,
    weights: CostWeights,
    max_time: int,
) -> list[Position] | None:
    """生成绕路候选。

    先禁止参考路径中与首次冲突相关的移动边，
    再使用现有 Space-Time A* 进行重新规划。

    这是局部绕路策略，不代表所有绕路方案的全局最优。
    """

    index = conflict.move_index

    if index + 1 >= len(reference_path):
        return None

    blocked_edge = (
        reference_path[index],
        reference_path[index + 1],
    )

    temporary_table = _DetourReservationTable(
        grid=grid,
        original=reservations,
        blocked_edge=blocked_edge,
    )

    try:
        path = plan_single_robot(
            grid=grid,
            robot_id=robot_id,
            reservations=temporary_table,
            weights=weights,
            max_time=max_time,
        )

    except RuntimeError:
        return None

    if not is_path_available(path, reservations):
        return None

    return path

def resolve_conflict(
    grid: GridMap,
    robot_id: int,
    reservations: ReservationTable,
    weights: CostWeights | None = None,
    max_time: int | None = None,
) -> ResolveResult:
    """为当前机器人比较等待和绕路方案。

    返回最终路径以及对应的决策日志。

    本函数只负责生成候选和选择路径，
    不负责向原始预约表写入最终路径。
    """

    if weights is None:
        weights = PURE_TIME

    if max_time is None:
        max_time = max(
            50,
            grid.width * grid.height * (len(grid.starts) + 1),
        )

    if max_time < 0:
        raise ValueError("max_time must be non-negative")

    if robot_id not in grid.starts:
        raise KeyError(f"robot {robot_id} has no start")

    if robot_id not in grid.goals:
        raise KeyError(f"robot {robot_id} has no goal")

    # 使用空预约表计算只考虑静态地图的参考路径。
    empty_table = ReservationTable(grid)

    try:
        reference_path = plan_single_robot(
            grid=grid,
            robot_id=robot_id,
            reservations=empty_table,
            weights=weights,
            max_time=max_time,
        )

    except RuntimeError as exc:
        raise RuntimeError(
            f"scene {grid.scene_type}, robot {robot_id}: "
            f"cannot find reference path: {exc}"
        ) from exc

    conflict = find_first_conflict(
        path=reference_path,
        reservations=reservations,
        robot_id=robot_id,
    )

    # 参考路径没有冲突时，直接使用。
    if conflict is None:
        return ResolveResult(
            path=reference_path,
            decision_log=[],
        )

    # 候选一：保持原有路线，在安全位置等待。
    wait_path = generate_wait_candidate(
        reference_path=reference_path,
        reservations=reservations,
        weights=weights,
        max_time=max_time,
    )

    # 候选二：改变空间路线，绕开冲突移动边。
    detour_path = generate_detour_candidate(
        grid=grid,
        robot_id=robot_id,
        reference_path=reference_path,
        conflict=conflict,
        reservations=reservations,
        weights=weights,
        max_time=max_time,
    )

    # 补充普通时空A*候选，避免局部绕路限制
    # 导致遗漏本来可以找到的合法路径。
    try:
        general_path = plan_single_robot(
            grid=grid,
            robot_id=robot_id,
            reservations=reservations,
            weights=weights,
            max_time=max_time,
        )

    except RuntimeError:
        general_path = None

    if general_path is not None:
        # 去掉等待动作，比较实际经过的空间路线。
        spatial_path = [general_path[0]]

        for position in general_path[1:]:
            if position != spatial_path[-1]:
                spatial_path.append(position)

        if spatial_path == reference_path:
            if (
                wait_path is None
                or path_cost(general_path, weights)
                < path_cost(wait_path, weights)
            ):
                wait_path = general_path

        else:
            if (
                detour_path is None
                or path_cost(general_path, weights)
                < path_cost(detour_path, weights)
            ):
                detour_path = general_path

    # 两种候选都不可行时，明确报告失败。
    if wait_path is None and detour_path is None:
        raise RuntimeError(
            f"scene {grid.scene_type}, robot {robot_id}: "
            "both wait and detour options are infeasible"
        )

    wait_cost = (
        path_cost(wait_path, weights)
        if wait_path is not None
        else inf
    )

    detour_cost = (
        path_cost(detour_path, weights)
        if detour_path is not None
        else inf
    )

    # 按总代价选择，相同代价时优先等待，
    # 保持决策结果可复现。
    if wait_cost <= detour_cost:
        chosen = "wait"
        selected_path = wait_path

        if detour_path is None:
            reason = "detour infeasible"
        elif abs(wait_cost - detour_cost) < 1e-12:
            reason = "equal cost; prefer wait"
        else:
            reason = "waiting has lower weighted cost"

    else:
        chosen = "detour"
        selected_path = detour_path

        if wait_path is None:
            reason = "waiting infeasible"
        else:
            reason = "detour has lower weighted cost"

    if selected_path is None:
        raise RuntimeError(
            f"scene {grid.scene_type}, robot {robot_id}: "
            "selected path is empty"
        )

    if not is_path_available(selected_path, reservations):
        raise RuntimeError(
            f"scene {grid.scene_type}, robot {robot_id}: "
            "selected path conflicts with reservations"
        )

    # 严格保持组内约定的七个日志字段。
    decision = {
        "time": conflict.time,
        "with_robot": conflict.with_robot,
        "position": conflict.position,
        "wait_option_cost": float(wait_cost),
        "detour_option_cost": float(detour_cost),
        "chosen": chosen,
        "reason": reason,
    }

    return ResolveResult(
        path=selected_path,
        decision_log=[decision],
    )