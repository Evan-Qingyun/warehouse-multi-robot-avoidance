"""公共数据接口定义（全组统一技术约定 v1.0，2026-12-23 确认）。

用途：定义 A/B/C/D 四个模块共享的数据结构（GridMap、PlanResult、
ConflictEvent、EvalRow），保证地图、规划结果、冲突事件和评测字段一致。
字段、统计与冲突口径以《操作手册》第 3 节为准；如需修改，由组长同步更新。
"""

from dataclasses import dataclass, field
from typing import Dict, List, Tuple, Set, Any


@dataclass
class GridMap:
    """地图与多机器人起终点。坐标为 (x, y)，四邻域移动，机器人编号为 0..n-1。"""

    width: int
    height: int
    obstacles: Set[Tuple[int, int]]
    starts: Dict[int, Tuple[int, int]]
    goals: Dict[int, Tuple[int, int]]
    scene_type: str  # crossroad / narrow / warehouse


@dataclass
class PlanResult:
    """一次规划的输出。paths 下标为时刻；makespan = max(len(path)-1)。"""

    paths: Dict[int, List[Tuple[int, int]]]
    makespan: int
    wait_steps: Dict[int, int] = field(default_factory=dict)
    turn_count: Dict[int, int] = field(default_factory=dict)
    decision_log: List[Dict[str, Any]] = field(default_factory=list)


@dataclass
class ConflictEvent:
    """路径冲突事件。robots 按 (i, j) 且 i < j；time/position 口径见操作手册 3.4。"""

    time: int
    robots: Tuple[int, int]
    type: str  # vertex / edge
    position: Tuple[int, int]


@dataclass
class EvalRow:
    """批量评测主表的一行，字段顺序与 results/main_table.csv 表头一致。"""

    scene: str
    planner: str
    conflicts: int
    success_rate: float
    makespan: int
    total_turns: int
    total_waits: int
