# 成员 B 工作手册：协同 A* 与双目标代价

> **文件用途**：B 的上手与工作手册，说明工作内容、实现步骤、验收清单和答辩要点。
>
> **功能分支**：`feat/B-planner`
>
> **角色定位**：核心算法负责人，实现预约表、Space-Time A*、按优先级协同规划、时间—物理双目标代价和“等待 vs 绕路”决策。
>
> **负责文件**：`reservation_table.py`、`space_time_astar.py`、`cooperative_planner.py`、`cost_model.py`、`conflict_resolver.py`（测试可放 `tests/test_B_*.py`）

开始前请先读 [总览与统一约定](README.md) 和仓库根目录 [README.md](../README.md)。时间、坐标、冲突、路径口径以总览第 3 节为准。

## 1. 你要做什么

一句话目标：**在 A 的 `GridMap` 上，先按固定优先级规划出无碰撞的协同路径，再让路径不仅省时间，也少转弯、少等待，并记录“让谁等、让谁绕”的决策依据。**

B 是项目的算法核心，A 的 `GridMap` 和 `PlanResult` 是输入输出载体，C 负责独立验证你的结果是否真的无碰撞，D 用你的 `decision_log` 讲清取舍。

### 1.1 工作内容总表

| 任务 | 具体要做什么 | 代码产出 | 完成标准 |
|---|---|---|---|
| 必做 1：预约表 | 记录和查询顶点的时空占用与边占用；把一条路径写入预约 | `reservation_table.py` | 能正确判断顶点、等待、反向边冲突；支持路径预约 |
| 必做 2：单机器人 Space-Time A* | 在静态地图和已有预约约束下，为单台机器人搜索不冲突的带时间戳路径，支持等待动作 | `space_time_astar.py` | 单机器人能找到合法最短路径；有预约时会等待或绕开 |
| 必做 3：固定优先级协同规划 | 按固定顺序逐车调用 Space-Time A*，每规划完一台就写入预约表，输出 `PlanResult` | `cooperative_planner.py` | 简单场景中多车都能规划出路径，等待步用重复坐标表示，`PlanResult` 字段完整 |
| 必做 4：双目标代价 | 实现时间 + 转弯/等待/启停的代价函数，权重可配置，并在搜索中按加权代价选择路径 | `cost_model.py`、权重配置 | 至少纯时间基线和两套双目标权重可运行；等待/转弯统计正确 |
| 必做 5：等待 vs 绕路决策 | 对冲突生成等待/绕路候选，比较总代价，选择更低者并输出决策日志 | `conflict_resolver.py` | 决策日志字段固定、可复现；D 能读取并在动画中提示 |
| 完善与交付 | 权重敏感性/取舍分析；写算法说明并参与答辩 | 结果分析材料、报告算法章节 | 能解释不同权重下的取舍和等待/绕路选择；诚实说明算法局限 |

### 1.2 你不负责的内容

- 不改 `interfaces.py`、根 README、`.gitignore`、`run_pipeline.py`。
- 不实现独立 A* 基线（A 负责，但你可以调用 A 的 `load_scene` 获取地图做测试）。
- 不写冲突检测器或主表（C 负责）；你的内部预约表不能当作冲突检测结果。
- 不做动画和最终报告整合（D 负责）。
- 主线算法全部 CPU，不需要 GPU。学习型权重/学习型冲突决策是可选加分，在主线闭环跑通前不建议投入。

## 2. 核心数据结构与算法教程

### 2.1 预约表 `ReservationTable`

**作用**：记录已经规划好的机器人“在什么时刻占用什么资源”，后规划的机器人查询它、避开它。它只供 B 的规划器内部使用，**C 的冲突检测不能依赖它**。

建议内部至少维护两张表：

```text
vertex[(x, y, t)] = robot_id
       表示某机器人占用时刻 t 的格子 (x, y)

edge[(u, v, t)] = robot_id
       表示某机器人从时刻 t 的格子 u 移动到时刻 t+1 的格子 v
       其中 u、v 都是 (x, y) 坐标
```

内部方法（由 B 自行设计；跨模块只要求总览 3.5 的 `plan_cooperative` 接口）：

```python
class ReservationTable:
    def clear(self) -> None: ...
    def is_vertex_free(self, pos, t) -> bool: ...
    def is_move_allowed(self, start, goal, t) -> bool: ...
    def reserve_path(self, path, robot_id) -> None: ...
```

**占用规则**：

- 对路径 `p[0..T]` 的每个时刻 `t` 占用顶点 `(p[t], t)`。
- 对每步移动 `t -> t+1`，占用有向边 `(p[t], p[t+1], t)`。
- 等待步 `p[t] == p[t+1]` 也要占用顶点 `(p[t], t+1)`（重复占用同一格的不同时刻）。
- `reserve_path` 应该只插入、不改别人的记录；若发现同一个 `(pos,t)` 已存在别的机器人，应抛出或记录错误。

**检查一步 `u -> v`（时刻 `t -> t+1`）是否与已有预约冲突**：

1. `v` 越界或在障碍中：非法。
2. `vertex[(v, t+1)]` 已被其他机器人占用：顶点冲突，不允许。
3. 反向边 `edge[(v, u, t)]` 已被其他机器人占用：迎面对换，不允许。
4. 起点 `vertex[(u,t)]` 或同向边 `edge[(u,v,t)]` 已被其他机器人占用：说明当前状态已经冲突，也应拒绝（保险检查）。

**提示**：检查反向边覆盖了标准 MAPF 的“迎面对换”边冲突；同方向的跟随则要按顶点占用判断：

- 例如前车在 `t` 时刻位于 `(x,y)`，在 `t+1` 时刻到达下一格；后车在 `t+1` 时刻进入 `(x,y)`。只要前车在 `t+1` 不在 `(x,y)`，两车在 `t+1` 不同格且没有对换，不构成冲突（一般允许跟随）。
- 若前车在 `t+1` 仍留在 `(x,y)`（等待），则 `vertex[(x,y,t+1)]` 已被占用，后车进入时会被目标顶点检查拦住。
- 因此 `is_move_allowed` 中必须始终检查目标顶点 `(v,t+1)`，不能只看反向边。

用 `t` 作为出发时刻，不要弄反成到达时刻。

### 2.2 `space_time_astar.py`：单机器人、带时间与预约的 A*

先实现**单机器人 Space-Time A***，即“给一个机器人和一张已有预约表，找一条不撞预约的最短路径”。多机器人协同由 `cooperative_planner.py` 按优先级逐车调用它。

内部接口（由 B 实现，供 `cooperative_planner.py` 调用）：

```python
def plan_single_robot(
    grid: GridMap,
    robot_id: int,
    reservations: ReservationTable,
    weights: CostWeights | None = None,
    max_time: int | None = None,
) -> list[tuple[int, int]]:
    ...
```

状态与扩展：

- 基本状态 `(x, y, t)`；起点的 `t = 0`。到达终点即可结束（无需等到全局 makespan）。
- 每个状态可以扩展 5 个动作：等待 `(x, y)`、上、下、左、右（在界内且非障碍）。
- 对每个动作先查预约表：目标顶点 `t+1` 是否被占、是否与已有边形成反向交换等；不合法则不扩展。
- 建议设置 `max_time` 上限（例如默认 `max(50, grid.width * grid.height * (len(grid.starts) + 1))`，可传参覆盖）。超过上限找不到就返回/抛出明确错误，避免无限搜索。
- 纯时间基线：每走一步或等待一步的代价都为 1；启发式 `h = 曼哈顿距离(当前, 终点)`（四邻域下是可采纳下界）。
- 用 `heapq`，堆元素建议 `(f, g, tie, x, y, t, ...)`，`tie` 递增保证确定性；用 `best_g[(x,y,t)]` 或带方向的扩展状态剪枝。
- 回溯 `parent` 得到 `path = [起点, ..., 终点]`，长度 `T+1`。

**加入双目标代价时的关键改动**：

- 如果要计算转弯和启停，仅靠 `(x,y,t)` 无法知道“上一次移动方向/是否在等待”，需要把状态扩展为 `(x, y, t, last_dir, last_action)` 或等价状态（`last_dir` 可取上一次实际移动方向，`last_action` 记录上一动作是移动/等待）。
- 访问过的状态剪枝要包含这些额外维度，否则同一位置/时间但不同朝向的最优代价会被错误合并。
- 边际步代价由 `CostModel` 给出：时间 + 转弯/等待/启停的物理代价。不能只在最后把路径物理代价加总而搜索时仍按纯时间，否则得到的“最优”不一定是加权后的最优。
- 若启发式仍取 `w_time * 曼哈顿距离`（并假设其他边际代价非负），一般仍是下界；在报告中如实说明权重设置，不必声称对任意权重都保证全局最优。

### 2.3 `cooperative_planner.py`：固定优先级协同规划

已确定的公共接口（见总览 3.5）：

```python
def plan_cooperative(
    grid: GridMap,
    weights: CostWeights | None = None,
    priority: list[int] | None = None,
    use_resolver: bool = False,
) -> PlanResult:
    ...
```

算法步骤：

1. 建立空 `ReservationTable`。
2. 确定规划顺序：`priority` 传入时按该顺序；`priority=None` 时固定为机器人编号升序 `sorted(grid.starts)`。规划顺序必须可复现并写进报告。
3. 对优先级列表中的每个机器人：
   - 调用 `plan_single_robot(...)`，只考虑静态障碍 + 当前预约表；
   - 若失败，必须抛出 `RuntimeError`，消息包含场景名与机器人编号，不得返回不完整的 `paths`；C 的批量评测负责捕获并记录失败；
   - 成功后把该路径写入预约表 `reserve_path(path, rid)`。
4. 汇总所有机器人的路径为 `PlanResult`：
   - `paths`：`{rid: list[coords]}`；
   - `makespan = max(len(p)-1 for p in paths.values())`；
   - `wait_steps`：按总览口径逐车统计；
   - `turn_count`：按总览口径逐车统计；
   - `decision_log`：未实现决策器时先留空列表 `[]`；实现 `conflict_resolver` 后填入决策日志。
5. 返回值前可自查每条路径起终点合法、内部预约不冲突；但这不是替代 C 的独立检测。

**注意**：按优先级逐车规划是贪心/次优的，不能声称得到全局最优 makespan；它的优点是简单、稳定、有明确的自有实现。更高优先级机器人先占资源，低优先级避让；如果允许高优先级“等待”就需要重新规划并回收预约，复杂度更高，见 2.5 的范围说明。

### 2.4 `cost_model.py`：时间—物理代价双目标

已确定的权重接口（见总览 3.6）：

```python
from dataclasses import dataclass

@dataclass(frozen=True)
class CostWeights:
    w_time: float = 1.0
    w_turn: float = 0.0
    w_wait: float = 0.0
    w_startstop: float = 0.0
```

统一代价公式：`C = w_time * Δt + w_turn * turn + w_wait * wait + w_startstop * startstop`。实现时需把总代价拆成每一步的增量代价，便于 A* 做最优决策：

- **时间代价**：每个时间步（移动或等待）都增加 `w_time`。若某机器人路径长度 `T+1`，时间部分为 `w_time * T`。
- **转弯代价**：当本次移动方向与上一次实际移动方向不同，增加 `w_turn`。
- **等待代价**：等待一步（`p[t] == p[t-1]`），在时间代价外额外增加 `w_wait`。
- **启停代价**：按总览 3.3，相邻动作在移动 `M` 与等待 `W` 之间每切换一次计 1 次，初始启动不计；启停次数 × `w_startstop` 计入代价，必须实际实现，不能只占位。

主实验统一使用以下三组配置（名称和权重已确定）：

| 配置名 | `w_time` | `w_turn` | `w_wait` | `w_startstop` | 用途 |
|---|---:|---:|---:|---:|---|
| `pure_time` | 1.0 | 0 | 0 | 0 | 纯时间基线 |
| `dual_w1` | 1.0 | 0.3 | 0.2 | 0.1 | 日常实验：轻微偏好少转弯少等待 |
| `dual_w2` | 1.0 | 0.8 | 0.5 | 0.3 | 消融/权衡：更强物理代价偏好 |

以上名称和权重已由组长确定，B 不得自行修改；三组都必须可用，并保证 C 能直接导入/传参。

自测示例：同一个简单路径，纯时间权重下 A* 走最短时间；给 `w_turn` 很大时，同样到达时间下应更偏好少转弯的路径。用构造的小地图验证。

### 2.5 `conflict_resolver.py`：等待 vs 绕路决策

**目标**：在冲突路口不只机械地“按固定优先级让后车等/绕”，而是估计不同方案的总代价，选择更低者，并记录日志给 C/D。

确定的第一版范围（必须实现）：

- 针对当前待规划机器人（低优先级）在搜索中遇到与已预约路径的冲突，生成两类候选：
  1. **等待候选**：允许/鼓励在安全格多等若干步，等待被占资源释放；可对等待动作施加/比较等待代价。
  2. **绕路候选**：把冲突顶点或边在冲突时刻临时视为不可用，重新规划一条绕开它的路径（或通过多目标状态返回候选）。
- 用 `CostModel` 计算候选的总代价（若增量路径代价已由 A* 内部累计，可直接比较总路径 cost）。
- 选择代价更低且合法的候选，写入 `decision_log`，再把最终路径写进预约表。若两者都不可行，报规划失败。
- `decision_log` 每条记录固定包含总览 3.7 规定的字段：发生时刻、与哪台机器人冲突、位置、两个候选的代价、最终选择（`"wait"`/`"detour"`）与原因。例如：

```python
{
    "time": 4,
    "with_robot": 0,
    "position": (3, 3),
    "wait_option_cost": 7.4,
    "detour_option_cost": 6.8,
    "chosen": "detour",
    "reason": "lower total weighted cost",
}
```

**范围提醒**：真正“让高优先级 A 等待一步、重新规划它并保持后续机器人无冲突”需要撤销/重建预约、重新规划 A 和所有低优先级机器人。它更有新意但难度高，只作为可选增强，不计入本阶段强制验收。强制验收范围是“后车等待 vs 后车绕路”的可比较候选并如实记录日志；不要把未实现的全局重规划写进报告。无论哪种版本，都必须在报告中明确 `decision_log` 的字段含义，并让 D 能读到。

### 2.6 统计函数的统一口径

在 `cooperative_planner.py` 或 `cost_model.py` 中提供：

```python
def count_waits(path): return sum(1 for a, b in zip(path, path[1:]) if a == b)

def count_turns(path):
    dirs = []
    for a, b in zip(path, path[1:]):
        if a == b:
            continue
        dirs.append((b[0] - a[0], b[1] - a[1]))
    return sum(1 for d1, d2 in zip(dirs, dirs[1:]) if d1 != d2)
```

`makespan = max(len(p) - 1 for p in paths.values())`。`wait_steps` 与 `turn_count` 要为**每个机器人 id** 给出，哪怕为 0。

## 3. 分步骤实现教程

### 第 1 步：建分支，读接口

```bash
cd ~/Desktop/人工智能导论/warehouse-multi-robot
git switch dev
git pull --ff-only
git switch -c feat/B-planner
git push -u origin feat/B-planner
```

如果已有分支，用 `git switch feat/B-planner`。先读 `interfaces.py` 的 `GridMap`/`PlanResult`，确认没落后于 `dev`。

### 第 2 步：先写预约表并通过单元测试

先不急着写 A*：用纯 Python 测试驱动 `ReservationTable`：

```python
t = ReservationTable()
t.reserve_path([(0, 0), (1, 0), (1, 0)], robot_id=0)
assert not t.is_vertex_free((1, 0), 1)
assert not t.is_vertex_free((1, 0), 2)
assert t.is_move_allowed((0, 0), (1, 0), 0) is False  # 已占用目标
```

重点测试：

- 同一时刻相同格子的顶点占用查询；
- 等待步的后续时刻也被占用；
- `u -> v` 与已有 `v -> u` 的反向边冲突；
- 插入后 `t -> t+1` 的边占用能被反向移动查到；
- 未占用资源返回可用。

### 第 3 步：实现单机器人 Space-Time A*

先用空预约表、无障碍小地图验证最短路径；再用有预置预约的场景验证会等待或绕行。写一个 `tests/test_B_planner.py`，用标准库 `unittest`：

```python
from interfaces import GridMap
from reservation_table import ReservationTable
from space_time_astar import plan_single_robot

g = GridMap(width=5, height=5, obstacles=set(),
            starts={0: (0, 2), 1: (4, 2)}, goals={0: (4, 2), 1: (0, 2)},
            scene_type="narrow")
t = ReservationTable()
path0 = plan_single_robot(g, 0, t)
t.reserve_path(path0, 0)
path1 = plan_single_robot(g, 1, t)
# 检查 path1 不与 path0 冲突、起点终点正确、每步合法
```

这里 `GridMap` 的构造只是 B 自己的最小测试数据；正式联调时必须用 A 的 `load_scene("...")` 返回的三类场景。

### 第 4 步：实现固定优先级协同规划

先调用 A 的场景（A 还没完成时可用自造的 mock `GridMap`，但不要改 A 的文件）：

```python
from map_loader import load_scene
from cooperative_planner import plan_cooperative

grid = load_scene("crossroad")
plan = plan_cooperative(grid)  # 纯时间权重默认
print(plan.makespan, plan.wait_steps, plan.turn_count)
assert all(p[0] == grid.starts[rid] and p[-1] == grid.goals[rid]
           for rid, p in plan.paths.items())
```

再请 C 的 `detect_conflicts(plan.paths)` 检查；理想结果：协同路径无冲突，独立 A* 路径有冲突（可与 A/C 一起验证）。

### 第 5 步：加入双目标代价与决策日志

1. 实现 `CostWeights` 与 `CostModel.step_cost(...)`，把移动/等待/转弯/启停的边际代价集中到 `cost_model.py`，不要散落在 A* 中。
2. 扩展 Space-Time A* 的状态以记住上一方向/动作，确保转弯和启停代价可在每一步累计。
3. 提供 `pure_time`、`dual_w1`、`dual_w2` 三组权重（配置方式与 C 约定，例如 `ablation_configs/*.json` 或模块中的字典）。
4. 实现 `conflict_resolver.py` 生成等待/绕路候选、比较代价、返回选中的路径和日志。
5. 加测试：同一场景不同权重下都能返回合法无碰撞路径；`turn_count` 与独立手算一致；`decision_log` 至少在某些冲突场景非空，且格式一致。

### 第 6 步：提交、推送、提 PR

```bash
git status
git add reservation_table.py space_time_astar.py cooperative_planner.py cost_model.py conflict_resolver.py tests/test_B_*.py
git commit -m "feat(B): 实现预约表、时空A*与固定优先级协同规划"
git fetch origin
git merge origin/dev
git push
```

到 GitHub 提 PR：**base 选 `dev`，compare 选 `feat/B-planner`**。PR 正文写清楚：

- 三个/五个模块分别实现了什么；
- 纯时间协同的测试命令与结果；
- 依赖 A 的 `load_scene`/C 的冲突检测器的情况（未完成时说明用 mock 验证过什么）；
- 权重配置和 `decision_log` 字段格式，提醒 C/D 可以直接使用。

## 4. 验收清单

- [ ] 预约表能正确查询/写入顶点与边占用，等待步也有逐时刻占用。
- [ ] 单机器人 Space-Time A* 在静态地图上能找到最短路径；有预约时会等待或绕开，起终点、边界、障碍合法。
- [ ] 固定优先级协同规划能输出 `PlanResult`：`paths`、`makespan`、每车 `wait_steps`、每车 `turn_count`、`decision_log`。
- [ ] `makespan == max(len(path)-1)`；等待步用重复坐标；不出现越界、穿障碍、瞬移。
- [ ] 调度结果可复现：同一地图、同一优先级、同一权重每次结果一致。
- [ ] 协同路径通过 C 独立冲突检测器的 0 冲突检查；对比 A 的独立基线确有冲突。
- [ ] 至少 `pure_time` 和两套双目标权重可配置运行；权重改变的取舍在结果中有体现。
- [ ] `decision_log` 字段固定、C/D 可读；没有虚报未实现的功能。
- [ ] 只改了自己分支上的负责文件；未修改 `interfaces.py`、`run_pipeline.py`、README、.gitignore。
- [ ] 已 push `feat/B-planner` 并提 PR 到 `dev`。

## 5. 与其他成员的接口

- **从 A**：拿到 `GridMap`（起终点批次、三类场景固定）；`load_scene("crossroad")` 等。
- **给 C**：`plan_cooperative(grid, weights=..., ...)` 返回 `PlanResult`；C 用 `detect_conflicts(plan.paths)` 独立检查，而不是读你的预约表。
- **给 D**：D 用 `PlanResult.paths` 播放动画、用 `decision_log` 在窗口提示“等待/绕路”原因、用 `wait_steps`/`turn_count`/`makespan` 显示指标。
- **给报告**：B 负责算法说明和权重取舍分析；不要宣称固定优先级协同 A* 是全局最优。

## 6. 常见 bug 清单

1. **时间下标差一**：预约顶点用的是到达时刻 `t+1`；边用的是出发时刻 `t`。写错会让冲突停在边界或一次都检测不到。
2. **忘了屏蔽反向边**：两车迎面对换是最容易漏掉的边冲突；`edge[(v,u,t)]` 检查必须做。
3. **等待未占用资源**：等待步也要占 `(pos, t+1)`；否则后车会合法地“撞上等待中的车”。
4. **只检查目标顶点**：别的机器人可能在 `t -> t+1` 从目标反向出来；需要同时检查反向边。
5. **扩展状态漏掉方向/等待状态**：启用转弯/启停代价后，`(x,y,t)` 会把不同历史合并，导致代价不最优或统计错误。
6. **在失败候选上弄脏预约表**：生成候选/回溯时要么用副本，要么最后只对选中路径 `reserve_path`。
7. **`decision_log` 太随意**：字段名和类型一开始就固定并告诉 C/D；不要中途变。
8. **只测空地图**：务必在 `crossroad`/`narrow`/`warehouse` 以及等待、对头场景测试；也要测规划失败能明确报错而不是卡死。
9. **性能**：小地图也会因无启发式或 horizon 过大变慢；先用 Manhattan 启发式、合理 `max_time`、必要时限制状态扩展。
10. **权重口径不一致**：`w_time` 是按单机器人路径时长还是全局 makespan，报告和 C 的指标解释要一致；有问题找组长统一。

## 7. 答辩/报告要点

- 为什么多机器人不能各自跑最短路：独立最优加在一起可能冲突。
- Space-Time A* 的状态、动作、预约表、反向边检查、等待。
- 优先级协同的流程和局限（贪心、次优），以及为什么要独立检测器验证。
- 双目标代价如何落地到每一步的边际代价；权重变化时 makespan 与转弯/等待的权衡。
- “等待 vs 绕路”的候选、代价、选择日志；诚实说明实现了哪一级范围、哪些是可选增强。
