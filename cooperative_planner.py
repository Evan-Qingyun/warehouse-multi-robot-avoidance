"""固定优先级多机器人协同规划。

按优先级逐台调用 Space-Time A*。
每台机器人规划成功后，将完整路径写入共享预约表。
"""

from __future__ import annotations

from cost_model import CostWeights, PURE_TIME, path_stats
from interfaces import GridMap, PlanResult
from reservation_table import Position, ReservationTable
from space_time_astar import plan_single_robot

def plan_cooperative(
    grid: GridMap,
    weights: CostWeights | None = None,
    priority: list[int] | None = None,
    use_resolver: bool = False,
) -> PlanResult:
    """按固定优先级规划全部机器人。

    priority=None 时按机器人编号升序规划。
    显式指定 priority 时，必须恰好包含每个机器人编号一次。
    use_resolver=True 需要 conflict_resolver 模块接入后才能使用。
    """
    robot_ids = set(grid.starts)

    if robot_ids != set(grid.goals):
        raise ValueError(
            f"scene {grid.scene_type}: "
            "starts and goals must contain the same robot ids"
        )

    order = sorted(robot_ids) if priority is None else list(priority)

    if len(order) != len(robot_ids) or set(order) != robot_ids:
        raise ValueError(
            f"scene {grid.scene_type}: "
            "priority must contain every robot id exactly once"
        )

    if use_resolver:
        raise NotImplementedError(
            "use_resolver=True requires conflict_resolver integration"
        )

    active_weights = PURE_TIME if weights is None else weights
    reservations = ReservationTable(grid)

    paths: dict[int, list[Position]] = {}
    wait_steps: dict[int, int] = {}
    turn_count: dict[int, int] = {}

    for robot_id in order:
        try:
            path = plan_single_robot(
                grid=grid,
                robot_id=robot_id,
                reservations=reservations,
                weights=active_weights,
            )
            stats = path_stats(path)
            reservations.reserve_path(path, robot_id)
        except (RuntimeError, ValueError, KeyError) as exc:
            raise RuntimeError(
                f"scene {grid.scene_type}, "
                f"robot {robot_id}: {exc}"
            ) from exc

        paths[robot_id] = path
        wait_steps[robot_id] = stats.wait_steps
        turn_count[robot_id] = stats.turn_count

    makespan = max(
        (len(path) - 1 for path in paths.values()),
        default=0,
    )

    return PlanResult(
        paths=paths,
        makespan=makespan,
        wait_steps=wait_steps,
        turn_count=turn_count,
        decision_log=[],
    )