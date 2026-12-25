"""C：统一的指标计算、路径校核和 EvalRow 生成。

统计口径以《操作手册》第 3 节为准：
- 等待步：t>=1 时 p[t] == p[t-1]；
- 转弯：连续实际移动方向发生变化（等待不改变上一次移动方向）；
- 启停：相邻动作在移动 M 与等待 W 之间切换；
- makespan：max(len(path)-1)。

校验思路参考了 openplan-labs/pymapf（MIT）的 Solution.violations 与
gdalle/MultiAgentPathFinding.jl（MIT）的个体/集体可行性分层，代码为独立实现。
"""

from __future__ import annotations

from typing import Mapping, Sequence

from conflict_detector import detect_conflicts
from interfaces import ConflictEvent, EvalRow, GridMap, PlanResult


def path_waits(path: Sequence[tuple[int, int]]) -> int:
    """路径的等待步数。"""
    return sum(1 for previous, current in zip(path, path[1:]) if previous == current)


def path_turns(path: Sequence[tuple[int, int]]) -> int:
    """路径的转弯数；等待不改变上次实际移动方向，也不算转弯。"""
    last_direction: tuple[int, int] | None = None
    turns = 0
    for previous, current in zip(path, path[1:]):
        direction = (current[0] - previous[0], current[1] - previous[1])
        if direction == (0, 0):
            continue
        if last_direction is not None and direction != last_direction:
            turns += 1
        last_direction = direction
    return turns


def path_startstop_count(path: Sequence[tuple[int, int]]) -> int:
    """路径的启停次数：相邻动作在移动 M 与等待 W 之间切换的次数。"""
    actions = ["W" if current == previous else "M"
               for previous, current in zip(path, path[1:])]
    return sum(1 for first, second in zip(actions, actions[1:]) if first != second)


def compute_makespan(paths: Mapping[int, Sequence[tuple[int, int]]]) -> int:
    """所有机器人到达时刻的最大值：max(len(path)-1)。"""
    return max((len(path) - 1 for path in paths.values()), default=0)


def plan_total_waits(plan: PlanResult) -> int:
    """汇总 PlanResult 中 B 填写的等待步数。"""
    return sum(plan.wait_steps.values())


def plan_total_turns(plan: PlanResult) -> int:
    """汇总 PlanResult 中 B 填写的转弯数。"""
    return sum(plan.turn_count.values())


def computed_wait_steps(plan: PlanResult) -> dict[int, int]:
    """由最终路径独立重算每个机器人的等待步数。"""
    return {robot_id: path_waits(path) for robot_id, path in sorted(plan.paths.items())}


def computed_turn_counts(plan: PlanResult) -> dict[int, int]:
    """由最终路径独立重算每个机器人的转弯数。"""
    return {robot_id: path_turns(path) for robot_id, path in sorted(plan.paths.items())}


def validate_path(grid: GridMap, robot_id: int, path: Sequence[tuple[int, int]]) -> list[str]:
    """检查单条路径是否合法，返回问题列表（空列表表示合法）。"""
    errors: list[str] = []

    if robot_id not in grid.starts or robot_id not in grid.goals:
        return [f"robot {robot_id}: not found in grid starts/goals"]
    if not path:
        return [f"robot {robot_id}: path is empty"]

    points = [tuple(point) for point in path]
    start = tuple(grid.starts[robot_id])
    goal = tuple(grid.goals[robot_id])

    if points[0] != start:
        errors.append(f"robot {robot_id}: path starts at {points[0]}, expected {start}")
    if points[-1] != goal:
        errors.append(f"robot {robot_id}: path ends at {points[-1]}, expected {goal}")

    for t, (x, y) in enumerate(points):
        if not (0 <= x < grid.width and 0 <= y < grid.height):
            errors.append(f"robot {robot_id}: out of bounds at t={t}: {points[t]}")
            continue
        if points[t] in grid.obstacles:
            errors.append(f"robot {robot_id}: on obstacle at t={t}: {points[t]}")

    for t in range(1, len(points)):
        previous = points[t - 1]
        current = points[t]
        if current == previous:
            continue  # 等待是合法的
        if abs(current[0] - previous[0]) + abs(current[1] - previous[1]) != 1:
            errors.append(
                f"robot {robot_id}: illegal move {previous} -> {current} at t={t}"
            )

    return errors


def validate_plan(grid: GridMap, plan: PlanResult) -> list[str]:
    """检查整个 PlanResult：路径合法性、makespan 与等待/转弯统计是否一致。"""
    errors: list[str] = []
    expected_ids = set(grid.starts)

    if set(grid.goals) != expected_ids:
        errors.append("grid.starts and grid.goals have different robot ids")

    path_ids = set(plan.paths)
    for robot_id in sorted(expected_ids - path_ids):
        errors.append(f"robot {robot_id}: missing path")
    for robot_id in sorted(path_ids - expected_ids):
        errors.append(f"robot {robot_id}: unexpected path id")

    for robot_id in sorted(expected_ids & path_ids):
        errors.extend(validate_path(grid, robot_id, plan.paths[robot_id]))

    computed_makespan = compute_makespan(plan.paths)
    if plan.makespan != computed_makespan:
        errors.append(
            f"PlanResult.makespan={plan.makespan}, expected {computed_makespan}"
        )

    for robot_id in sorted(expected_ids & path_ids):
        path = plan.paths[robot_id]
        expected_waits = path_waits(path)
        expected_turns = path_turns(path)

        if robot_id not in plan.wait_steps:
            errors.append(f"robot {robot_id}: wait_steps missing")
        elif plan.wait_steps[robot_id] != expected_waits:
            errors.append(
                f"robot {robot_id}: wait_steps={plan.wait_steps[robot_id]}, expected {expected_waits}"
            )

        if robot_id not in plan.turn_count:
            errors.append(f"robot {robot_id}: turn_count missing")
        elif plan.turn_count[robot_id] != expected_turns:
            errors.append(
                f"robot {robot_id}: turn_count={plan.turn_count[robot_id]}, expected {expected_turns}"
            )

    for robot_id in sorted(set(plan.wait_steps) - expected_ids):
        errors.append(f"robot {robot_id}: unexpected wait_steps id")
    for robot_id in sorted(set(plan.turn_count) - expected_ids):
        errors.append(f"robot {robot_id}: unexpected turn_count id")
    if not isinstance(plan.decision_log, list):
        errors.append("PlanResult.decision_log must be a list")

    return errors


def compute_eval_row(
    scene: str,
    planner_name: str,
    grid: GridMap,
    plan: PlanResult,
    conflicts: Sequence[ConflictEvent] | None = None,
) -> EvalRow:
    """按统一口径生成一行评测结果。

    只有全部机器人路径合法且冲突数为 0 才取 success_rate=1.0，否则为 0.0。
    冲突数由独立的 detect_conflicts(paths) 得到，不依赖规划器内部状态。
    """
    events = list(detect_conflicts(plan.paths) if conflicts is None else conflicts)
    issues = validate_plan(grid, plan)
    success = 1.0 if not issues and not events else 0.0
    return EvalRow(
        scene=scene,
        planner=planner_name,
        conflicts=len(events),
        success_rate=success,
        makespan=plan.makespan,
        total_turns=plan_total_turns(plan),
        total_waits=plan_total_waits(plan),
    )
