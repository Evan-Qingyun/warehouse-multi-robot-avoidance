from dataclasses import dataclass, field
from typing import Dict, List, Tuple, Set, Any


@dataclass
class GridMap:
    width: int
    height: int
    obstacles: Set[Tuple[int, int]]
    starts: Dict[int, Tuple[int, int]]
    goals: Dict[int, Tuple[int, int]]
    scene_type: str  # crossroad / narrow / warehouse


@dataclass
class PlanResult:
    paths: Dict[int, List[Tuple[int, int]]]
    makespan: int
    wait_steps: Dict[int, int] = field(default_factory=dict)
    turn_count: Dict[int, int] = field(default_factory=dict)
    decision_log: List[Dict[str, Any]] = field(default_factory=list)


@dataclass
class ConflictEvent:
    time: int
    robots: Tuple[int, int]
    type: str  # vertex / edge
    position: Tuple[int, int]


@dataclass
class EvalRow:
    scene: str
    planner: str
    conflicts: int
    success_rate: float
    makespan: int
    total_turns: int
    total_waits: int
