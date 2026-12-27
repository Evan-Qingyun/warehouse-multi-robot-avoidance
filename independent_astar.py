import heapq
from interfaces import GridMap, PlanResult


def _astar(grid, start, goal):
    def h(p): return abs(p[0]-goal[0]) + abs(p[1]-goal[1])
    open_set = [(h(start), 0, start)]
    cost = {start: 0}; parent = {}
    while open_set:
        _, g, u = heapq.heappop(open_set)
        if g != cost[u]: continue
        if u == goal:
            path = [u]
            while u in parent:
                u = parent[u]; path.append(u)
            return path[::-1]
        for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)):
            v = (u[0]+dx, u[1]+dy)
            if not (0 <= v[0] < grid.width and 0 <= v[1] < grid.height) or v in grid.obstacles: continue
            ng = g + 1
            if ng < cost.get(v, 10**18):
                cost[v] = ng; parent[v] = u
                heapq.heappush(open_set, (ng + h(v), ng, v))
    raise ValueError("unreachable")


def _turns(path):
    return sum((path[i][0]-path[i-1][0], path[i][1]-path[i-1][1]) != (path[i-1][0]-path[i-2][0], path[i-1][1]-path[i-2][1]) for i in range(2, len(path)))


def plan_independent(grid: GridMap) -> PlanResult:
    paths = {}; turns = {}
    for rid in sorted(grid.starts):
        try: paths[rid] = _astar(grid, grid.starts[rid], grid.goals[rid])
        except ValueError as exc: raise ValueError(f"robot {rid} cannot reach goal in scene {grid.scene_type}") from exc
        turns[rid] = _turns(paths[rid])
    return PlanResult(paths=paths, makespan=max(len(p)-1 for p in paths.values()), wait_steps={rid: 0 for rid in paths}, turn_count=turns, decision_log=[])
