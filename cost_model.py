"""仓储多机器人协同规划：时间与物理代价模型。

支持纯时间代价和双目标加权代价。
同时提供单步增量代价与完整路径代价计算，
供后续 Space-Time A* 搜索和协同规划使用。
"""

from __future__ import annotations

from dataclasses import dataclass

Position = tuple[int, int]
Direction = tuple[int, int]

@dataclass(frozen=True)
class CostWeights:
    """小组统一规定的代价权重。"""

    w_time: float = 1.0
    w_turn: float = 0.0
    w_wait: float = 0.0
    w_startstop: float = 0.0

# 三组固定实验权重
PURE_TIME = CostWeights()

DUAL_W1 = CostWeights(
    w_time=1.0,
    w_turn=0.3,
    w_wait=0.2,
    w_startstop=0.1,
)

DUAL_W2 = CostWeights(
    w_time=1.0,
    w_turn=0.8,
    w_wait=0.5,
    w_startstop=0.3,
)

WEIGHT_CONFIGS = {
    "pure_time": PURE_TIME,
    "dual_w1": DUAL_W1,
    "dual_w2": DUAL_W2,
}

@dataclass(frozen=True)
class PathStats:
    """一条路径的统计信息。"""

    arrival_time: int
    turn_count: int
    wait_steps: int
    startstop_count: int

def get_direction(
    start: Position,
    goal: Position,
) -> Direction:
    """获取移动方向，原地等待返回 (0, 0)。"""
    dx = goal[0] - start[0]
    dy = goal[1] - start[1]

    if abs(dx) + abs(dy) > 1:
        raise ValueError(
            f"invalid move: {start} -> {goal}"
        )

    return dx, dy

def step_cost(
    start: Position,
    goal: Position,
    last_direction: Direction | None = None,
    last_was_wait: bool | None = None,
    weights: CostWeights | None = None,
) -> float:
    """计算从当前状态到下一状态的增量代价。

    last_direction 表示上一次实际移动方向。
    last_was_wait 表示上一步是否为等待。
    首次行动时，两者均为 None。
    """
    if weights is None:
        weights = PURE_TIME

    direction = get_direction(start, goal)
    is_wait = direction == (0, 0)

    # 移动和等待都会消耗一个时间步。
    cost = weights.w_time

    # 等待代价
    if is_wait:
        cost += weights.w_wait

    # 只有实际移动方向改变时才产生转弯代价。
    if (
        not is_wait
        and last_direction is not None
        and direction != last_direction
    ):
        cost += weights.w_turn

    # 移动和等待之间的切换产生启停代价。
    # 第一次行动不计算初始启动。
    if (
        last_was_wait is not None
        and last_was_wait != is_wait
    ):
        cost += weights.w_startstop

    return cost

def path_stats(path: list[Position]) -> PathStats:
    """统计到达时间、转弯、等待和启停次数。"""
    if not path:
        raise ValueError("path cannot be empty")

    turns = 0
    waits = 0
    startstops = 0

    last_direction: Direction | None = None
    last_was_wait: bool | None = None

    for start, goal in zip(path, path[1:]):
        direction = get_direction(start, goal)
        is_wait = direction == (0, 0)

        if is_wait:
            waits += 1
        else:
            # 等待不改变上一次实际移动方向。
            if (
                last_direction is not None
                and direction != last_direction
            ):
                turns += 1

            last_direction = direction

        if (
            last_was_wait is not None
            and last_was_wait != is_wait
        ):
            startstops += 1

        last_was_wait = is_wait

    return PathStats(
        arrival_time=len(path) - 1,
        turn_count=turns,
        wait_steps=waits,
        startstop_count=startstops,
    )

def path_cost(
    path: list[Position],
    weights: CostWeights | None = None,
) -> float:
    """根据统一公式计算一条完整路径的总代价。"""
    if weights is None:
        weights = PURE_TIME

    stats = path_stats(path)

    return (
        weights.w_time * stats.arrival_time
        + weights.w_turn * stats.turn_count
        + weights.w_wait * stats.wait_steps
        + weights.w_startstop * stats.startstop_count
    )

def total_cost(
    paths: dict[int, list[Position]],
    weights: CostWeights | None = None,
) -> float:
    """计算全部机器人的路径总代价。"""
    return sum(
        (path_cost(path, weights) for path in paths.values()),
        0.0,
    )

if __name__ == "__main__":
    from math import isclose

    # 动作序列：右移、右移、等待、等待、下移。
    example_path = [
        (0, 0),
        (1, 0),
        (2, 0),
        (2, 0),
        (2, 0),
        (2, 1),
    ]

    stats = path_stats(example_path)

    print("arrival_time:", stats.arrival_time)
    print("turn_count:", stats.turn_count)
    print("wait_steps:", stats.wait_steps)
    print("startstop_count:", stats.startstop_count)

    assert stats.arrival_time == 5
    assert stats.turn_count == 1
    assert stats.wait_steps == 2
    assert stats.startstop_count == 2

    for name, weights in WEIGHT_CONFIGS.items():
        cost = path_cost(example_path, weights)
        print(f"{name}: {cost:.2f}")

    assert isclose(path_cost(example_path, PURE_TIME), 5.0)
    assert isclose(path_cost(example_path, DUAL_W1), 5.9)
    assert isclose(path_cost(example_path, DUAL_W2), 7.4)

    print("cost_model self-check OK")