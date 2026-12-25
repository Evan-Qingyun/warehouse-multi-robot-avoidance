"""C：独立冲突检测器（只读取最终路径，不依赖任何规划器内部状态）。

项目口径见《操作手册》第 3.4 节：
- vertex：同一时刻两车在同一格；
- edge：一步内两车迎面对换位置（只统计真正的对换，同一格里的同时等待只算 vertex）。

参考思路（独立实现，未复制上游代码）：
- openplan-labs/pymapf（MIT）pymapf/core/solver.py 的 find_first_conflict / Solution.violations
- gdalle/MultiAgentPathFinding.jl（MIT）src/structs/feasibility.jl 的冲突与可行性检查
"""

from __future__ import annotations

from typing import Iterable, Mapping, Sequence

from interfaces import ConflictEvent

PathMap = Mapping[int, Sequence[tuple[int, int]]]


def detect_conflicts(paths: PathMap) -> list[ConflictEvent]:
    """检测所有机器人的路径冲突，返回按 (time, robots, type) 排序的事件列表。

    参数 ``paths``：``{robot_id: [(x, y), ...]}``，下标即时刻。
    一条路径结束后该机器人不再参与后续时刻的冲突检测。
    每条冲突事件单独记录：顶点冲突的 ``time`` 是共处时刻；边冲突的
    ``time`` 是交换开始时刻，``position`` 为 ``p_i[t]``（``i < j``）。
    """
    robot_ids = sorted(paths)
    events: list[ConflictEvent] = []

    for index, i in enumerate(robot_ids):
        path_i = paths[i]
        for j in robot_ids[index + 1:]:
            path_j = paths[j]
            shared = min(len(path_i), len(path_j))

            # 顶点冲突：同一整数时刻占用同一格。
            for t in range(shared):
                if path_i[t] == path_j[t]:
                    events.append(
                        ConflictEvent(
                            time=t,
                            robots=(i, j),
                            type="vertex",
                            position=tuple(path_i[t]),
                        )
                    )

            # 边冲突：t -> t+1 期间两车从不同格子互相对换。
            for t in range(shared - 1):
                swapping = (
                    path_i[t] != path_j[t]
                    and path_i[t] == path_j[t + 1]
                    and path_j[t] == path_i[t + 1]
                )
                if swapping:
                    events.append(
                        ConflictEvent(
                            time=t,
                            robots=(i, j),
                            type="edge",
                            position=tuple(path_i[t]),
                        )
                    )

    events.sort(key=lambda event: (event.time, event.robots, event.type))
    return events


def count_conflict_types(events: Iterable[ConflictEvent]) -> dict[str, int]:
    """按类型统计冲突事件数，用于失败归因。"""
    counts = {"vertex": 0, "edge": 0}
    for event in events:
        if event.type not in counts:
            raise ValueError(f"unknown conflict type: {event.type!r}")
        counts[event.type] += 1
    return counts


def is_conflict_free(paths: PathMap) -> bool:
    """路径集合没有任何冲突时返回 True。"""
    return not detect_conflicts(paths)
