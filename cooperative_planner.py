"""固定优先级多机器人协同规划。

支持两种规划模式：
1. 普通固定优先级 Space-Time A*。
2. 启用等待与绕路候选比较的协同规划。

每台机器人规划成功后，将最终选中的路径
写入共享时空预约表。
"""

from __future__ import annotations

from cost_model import CostWeights, PURE_TIME, path_stats
from interfaces import GridMap, PlanResult
from reservation_table import Position, ReservationTable
from space_time_astar import plan_single_robot
from conflict_resolver import resolve_conflict

def plan_cooperative(
    grid: GridMap,
    weights: CostWeights | None = None,
    priority: list[int] | None = None,
    use_resolver: bool = False,
) -> PlanResult:
    """按固定优先级规划全部机器人。

    参数：
        grid：地图及所有机器人起终点。
        weights：代价权重，默认使用纯时间代价。
        priority：机器人规划顺序，默认编号升序。
        use_resolver：是否启用等待与绕路决策器。

    返回：
        包含全部机器人路径、完成时间、等待次数、
        转弯次数及决策日志的 PlanResult。
    """

    robot_ids = set(grid.starts)

    # 检查起点和终点中的机器人编号是否一致。
    if robot_ids != set(grid.goals):
        raise ValueError(
            f"scene {grid.scene_type}: "
            "starts and goals must contain the same robot ids"
        )

    # 默认使用编号升序，也允许指定规划顺序。
    order = (
        sorted(robot_ids)
        if priority is None
        else list(priority)
    )

    # 每个机器人必须恰好出现一次。
    if len(order) != len(robot_ids) or set(order) != robot_ids:
        raise ValueError(
            f"scene {grid.scene_type}: "
            "priority must contain every robot id exactly once"
        )

    # 默认使用纯时间权重。
    active_weights = PURE_TIME if weights is None else weights

    # 每次规划都创建独立的预约表。
    reservations = ReservationTable(grid)

    paths: dict[int, list[Position]] = {}
    wait_steps: dict[int, int] = {}
    turn_count: dict[int, int] = {}
    decision_log: list[dict] = []

    # 按照固定优先级依次规划每台机器人。
    for robot_id in order:
        try:
            if use_resolver:
                # 启用等待与绕路候选比较。
                result = resolve_conflict(
                    grid=grid,
                    robot_id=robot_id,
                    reservations=reservations,
                    weights=active_weights,
                )

                path = result.path
                robot_log = result.decision_log

            else:
                # 普通时空 A* 协同规划。
                path = plan_single_robot(
                    grid=grid,
                    robot_id=robot_id,
                    reservations=reservations,
                    weights=active_weights,
                )

                robot_log = []

            # 不允许返回空路径。
            if not path:
                raise RuntimeError("empty path returned")

            # 检查起点是否正确。
            if path[0] != grid.starts[robot_id]:
                raise RuntimeError(
                    f"incorrect start position: {path[0]}"
                )

            # 检查终点是否正确。
            if path[-1] != grid.goals[robot_id]:
                raise RuntimeError(
                    f"incorrect goal position: {path[-1]}"
                )

            # 统计等待、转弯及启停信息。
            stats = path_stats(path)

            # 只预约最终选中的路径。
            # 未选中的候选不会污染共享预约表。
            reservations.reserve_path(
                path,
                robot_id,
            )

        except (RuntimeError, ValueError, KeyError) as exc:
            raise RuntimeError(
                f"scene {grid.scene_type}, "
                f"robot {robot_id}: {exc}"
            ) from exc

        # 保存当前机器人的规划结果。
        paths[robot_id] = path
        wait_steps[robot_id] = stats.wait_steps
        turn_count[robot_id] = stats.turn_count

        # 汇总决策日志。
        decision_log.extend(robot_log)

    # 完成时间等于所有机器人到达时刻的最大值。
    makespan = max(
        (len(path) - 1 for path in paths.values()),
        default=0,
    )

    return PlanResult(
        paths=paths,
        makespan=makespan,
        wait_steps=wait_steps,
        turn_count=turn_count,
        decision_log=decision_log,
    )