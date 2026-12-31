"""多机器人协同规划的时空预约表。

预约规则：
- vertex[(x, y, t)] 表示机器人在时刻 t 占用某个顶点。
- edge[((x1, y1), (x2, y2), t)] 表示机器人在 t -> t+1
  这一步执行了一次移动。
- 反向边会被视为冲突，防止两台机器人迎面对换。
"""

from __future__ import annotations

from collections.abc import Iterable
from typing import Optional

Position = tuple[int, int]

class ReservationTable:
    """记录已经规划机器人的时空占用情况。"""

    def __init__(
        self,
        grid: object | None = None,
        *,
        width: int | None = None,
        height: int | None = None,
        obstacles: Iterable[Position] | None = None,
    ) -> None:
        """创建预约表。

        参数 grid 可选。若传入 GridMap，将自动读取 width、height 和
        obstacles；也可以直接传入 width、height、obstacles。
        """
        self.vertex: dict[tuple[Position, int], int] = {}
        self.edge: dict[tuple[Position, Position, int], int] = {}

        self.width: int | None = width
        self.height: int | None = height
        self.obstacles: set[Position] = set(obstacles or [])

        if grid is not None:
            grid_width = getattr(grid, "width", None)
            grid_height = getattr(grid, "height", None)
            grid_obstacles = getattr(grid, "obstacles", None)

            if grid_width is not None:
                self.width = int(grid_width)
            if grid_height is not None:
                self.height = int(grid_height)
            if grid_obstacles is not None:
                self.obstacles = set(grid_obstacles)

    def clear(self) -> None:
        """清空全部顶点和边预约。"""
        self.vertex.clear()
        self.edge.clear()

    def _position_is_valid(self, pos: Position) -> bool:
        """检查坐标是否在地图内且不是障碍物。

        如果创建预约表时没有提供地图尺寸，则只检查障碍物集合。
        """
        if pos in self.obstacles:
            return False

        if self.width is not None:
            if not 0 <= pos[0] < self.width:
                return False

        if self.height is not None:
            if not 0 <= pos[1] < self.height:
                return False

        return True

    def is_vertex_free(
        self,
        pos: Position,
        t: int,
        robot_id: Optional[int] = None,
    ) -> bool:
        """判断某个顶点在某个时刻是否可用。

        robot_id 传入时，自己的预约不视为冲突；
        不传入时，只要该顶点已有预约就视为不可用。
        """
        owner = self.vertex.get((pos, t))

        if owner is None:
            return True

        if robot_id is not None and owner == robot_id:
            return True

        return False

    def is_move_allowed(
        self,
        start: Position,
        goal: Position,
        t: int,
        robot_id: Optional[int] = None,
    ) -> bool:
        """检查 start -> goal 在 t -> t+1 是否允许。

        检查内容：
        1. 目标坐标是否越界或为障碍物；
        2. 目标顶点 (goal, t+1) 是否被占用；
        3. 是否与已有预约形成反向边冲突；
        4. 当前起点和同向边是否已经被其他机器人占用。
        """
        if not self._position_is_valid(start):
            return False

        if not self._position_is_valid(goal):
            return False

        # 只允许上下左右移动一格，或者原地等待。
        distance = abs(start[0] - goal[0]) + abs(start[1] - goal[1])
        if distance > 1:
            return False

        # 等待或移动都必须检查到达时刻的目标顶点。

        # 等待或移动都必须检查到达时刻的目标顶点。
        if not self.is_vertex_free(goal, t + 1, robot_id):
            return False

        # 已有机器人在同一时刻执行 goal -> start，
        # 当前机器人执行 start -> goal，会发生迎面对换。
        reverse_edge = (goal, start, t)
        reverse_owner = self.edge.get(reverse_edge)
        if reverse_owner is not None and reverse_owner != robot_id:
            return False

        # 保险检查：出发顶点不能被其他机器人占用。
        if not self.is_vertex_free(start, t, robot_id):
            return False

        # 同向边已经被其他机器人使用时，也拒绝重复占用。
        same_edge = (start, goal, t)
        same_edge_owner = self.edge.get(same_edge)
        if same_edge_owner is not None and same_edge_owner != robot_id:
            return False

        return True

    def reserve_path(
        self,
        path: list[Position] | tuple[Position, ...],
        robot_id: int,
    ) -> None:
        """写入一条机器人的完整路径。

        path[t] 表示机器人在时刻 t 的位置。
        如果发现与其他机器人已有预约冲突，则抛出 ValueError，
        并且不会把这条路径的一部分写入预约表。
        """
        if not path:
            raise ValueError("cannot reserve an empty path")

        normalized_path = [tuple(pos) for pos in path]

        # 先完整检查，避免失败后留下半条预约。
        for t, pos in enumerate(normalized_path):
            if not self._position_is_valid(pos):
                raise ValueError(
                    f"invalid position {pos} at time {t} "
                    f"for robot {robot_id}"
                )

            if not self.is_vertex_free(pos, t, robot_id):
                owner = self.vertex.get((pos, t))
                raise ValueError(
                    f"vertex conflict at {pos}, time {t}: "
                    f"robot {owner} already reserved it"
                )

        for t, (start, goal) in enumerate(
            zip(normalized_path, normalized_path[1:])
        ):
            if not self.is_move_allowed(start, goal, t, robot_id):
                reverse_owner = self.edge.get((goal, start, t))

                if reverse_owner is not None and reverse_owner != robot_id:
                    raise ValueError(
                        f"edge conflict between robot {robot_id} "
                        f"and robot {reverse_owner} at time {t}: "
                        f"{start}->{goal}"
                    )

                raise ValueError(
                    f"move {start}->{goal} at time {t} "
                    f"is not allowed for robot {robot_id}"
                )

        # 所有检查都通过后，再正式写入。
        for t, pos in enumerate(normalized_path):
            self.vertex[(pos, t)] = robot_id

        for t, (start, goal) in enumerate(
            zip(normalized_path, normalized_path[1:])
        ):
            self.edge[(start, goal, t)] = robot_id

    def get_vertex_owner(
        self,
        pos: Position,
        t: int,
    ) -> Optional[int]:
        """返回某个顶点预约的机器人编号，没有预约则返回 None。"""
        return self.vertex.get((pos, t))

    def get_edge_owner(
        self,
        start: Position,
        goal: Position,
        t: int,
    ) -> Optional[int]:
        """返回某条边预约的机器人编号，没有预约则返回 None。"""
        return self.edge.get((start, goal, t))

if __name__ == "__main__":
    # 简单自检：机器人 0 预约一条包含等待的路径。
    table = ReservationTable(width=5, height=5)

    table.reserve_path(
        [(0, 0), (1, 0), (1, 0), (2, 0)],
        robot_id=0,
    )

    assert not table.is_vertex_free((1, 0), 1)
    assert not table.is_vertex_free((1, 0), 2)

    # 目标位置已被机器人 0 占用，因此机器人 1 不能进入。
    assert not table.is_move_allowed((0, 0), (1, 0), 0)

    # 没有预约的位置可以使用。
    assert table.is_move_allowed((4, 4), (4, 3), 0)

    print("reservation_table self-check OK")