# 成员 C 工作手册：独立冲突检测与批量评测

> **文件用途**：C 的上手与工作手册，说明工作内容、实现步骤、验收清单和答辩要点。
>
> **功能分支**：`feat/C-eval`
>
> **角色定位**：验证与统计负责人，保证实验结果可信、可追溯。
>
> **负责文件**：`conflict_detector.py`、`batch_runner.py`、`metrics.py`、消融配置、`results/main_table.csv`、`results/ablation_*.csv`（测试可放 `tests/test_C_*.py`）

开始前请先读 [总览与统一约定](README.md) 和仓库根目录 [README.md](../README.md)。冲突定义、时间下标、统计口径以总览第 3 节为准。

## 1. 你要做什么

一句话目标：**只根据最终路径独立检测所有冲突，对独立 A*、纯时间协同 A*、双目标协同 A* 用同一套指标批量评测，产出主表、消融表和失败归因。**

你的冲突检测器是一个“外部审计员”：不读 B 的预约表、不调用 B 的内部状态，只吃路径输出。这样 B 说“我无碰撞”不算数，必须通过你的独立检测才算数。

### 1.1 工作内容总表

| 任务 | 具体要做什么 | 产出 | 完成标准 |
|---|---|---|---|
| 必做 1：独立冲突检测器 | 只看路径检测顶点冲突和边冲突，输出冲突事件列表；写合成路径单元测试 | `conflict_detector.py`、`tests/test_C_*.py` | 顶点、边、等待、路径长度不同等样例均判定正确；对 A 的独立 A* 路径能报出冲突 |
| 必做 2：指标统计与校核 | 计算等待、转弯、makespan；把检测结果整理成 `EvalRow`；校验 B 的统计 | `metrics.py` | 统计口径与总览一致；能发现并报告与 B 统计不一致的情况 |
| 必做 3：批量评测主表 | 编写批量入口，用同一批起终点跑三类场景 × 多种规划器，写出完整 CSV | `batch_runner.py`、`results/main_table.csv` | 主表字段完整；独立 A* 有冲突、协同 A* 为 0；动画案例可追溯到主表真实行 |
| 必做 4：权重消融 | 用 `ablation_configs/` 配置 2—3 组权重或开关并运行对比 | `results/ablation_*.csv` | 消融表可复现；能作为权衡曲线的数据来源 |
| 必做 5：失败归因与交付 | 统计顶点/边冲突占比和失败案例；整理分析结果供报告和 D 使用 | 失败案例清单、分析与图表数据、报告评测章节 | 能解释指标变化和失败原因；报告数字与主表一致 |

### 1.2 你不负责的内容

- 不实现规划器（A 的 `independent_astar.py`、B 的 `cooperative_planner.py` 由他们负责）。
- 不修改 `interfaces.py`、`run_pipeline.py`、README、.gitignore。
- 不做最终动画（可提供数据，D 做 `animate.py`）。
- 不依赖 B 的预约表做检测；那是“自己检查自己”，不能算独立验证。
- 全部 CPU，不需要 GPU。

## 2. 技术与统计口径

### 2.1 冲突检测器 `conflict_detector.py`

公共接口（已确定，见总览 3.5）：

```python
from interfaces import ConflictEvent

def detect_conflicts(paths: dict[int, list[tuple[int, int]]]) -> list[ConflictEvent]:
    ...
```

只接收路径映射；也可以加一个接受 `PlanResult` 的便捷包装，但核心函数只依赖 `paths`。

对每对机器人 `i < j`、每个时刻检查（时刻下标从 0 开始，`path[t]` 是 t 时刻位置）：

**顶点冲突**：

- 若 `t < len(path_i)` 且 `t < len(path_j)` 且 `path_i[t] == path_j[t]`：
  生成 `ConflictEvent(time=t, robots=(i, j), type="vertex", position=path_i[t])`。
- 包括两台都在等、或一台等另一台进入同格的情况。

**边冲突**：

- 若 `t + 1 < len(path_i)` 且 `t + 1 < len(path_j)`，且
  `path_i[t] == path_j[t+1]` 同时 `path_j[t] == path_i[t+1]`：
  生成 `ConflictEvent(time=t, robots=(i, j), type="edge", position=path_i[t])`。
- `time` 记录交换**开始**的时刻 `t`（交换发生在 `t -> t+1`）；`position` 记录 `path_i[t]`（i<j 的那台车的位置）。D 高亮时可用两台机器人在该时刻的位置。

**必须遵守**：

- 同一对机器人同方向跟随不算边冲突；是否顶点冲突由整数时刻的位置决定。
- 一条路径结束后（`t >= len(path)`）机器人不再算作占用；不同长度路径不得越界索引。
- 只检测不同机器人之间，不检测机器人自己和自己；`robots` 始终按 `i < j` 排序，避免重复上报。
- 同一冲突只报一次；最终结果按 `(time, robots, type)` 排序，方便复现和比对。
- 不对路径的“相邻格是否合法”做静默容错；如要做路径合法性检查，可单独报错或另写校验函数，别把非法路径误判成无冲突。

**伪代码**：

```text
events = []
for i < j in sorted(robot ids):
    n = max(len(paths[i]), len(paths[j]))
    for t in range(n):
        if t < len_i and t < len_j and paths[i][t] == paths[j][t]:
            events.append(vertex event at t)
        if t + 1 < len_i and t + 1 < len_j:
            if paths[i][t] == paths[j][t+1] and paths[j][t] == paths[i][t+1]:
                events.append(edge event at t, position paths[i][t])
return sorted(events, key=...)
```

### 2.2 单元测试样例（务必手算期望）

用标准库 `unittest` 放在 `tests/test_C_conflicts.py`：

```python
# 顶点冲突：t=1 同时在 (1,0)
paths = {0: [(0, 0), (1, 0)], 1: [(0, 1), (1, 0)]}
# 期望：1 个 vertex，time=1，robots=(0,1)，position=(1,0)

# 边冲突：t=0 -> t=1 两车对换
paths = {0: [(0, 0), (1, 0)], 1: [(1, 0), (0, 0)]}
# 期望：1 个 edge，time=0；不应误报顶点冲突（t=0 位置不同，t=1 位置不同）

# 等待被撞：t=1 两车都在 (0,0)
paths = {0: [(0, 0), (0, 0)], 1: [(1, 0), (0, 0)]}
# 期望：vertex，time=1

# 同向跟随不算边冲突：相邻时刻位置不同
paths = {0: [(0, 0), (1, 0), (2, 0)], 1: [(1, 0), (2, 0), (3, 0)]}
# 期望：0 个冲突

# 路径长度不同：短的先到达离场，不应越界或再报冲突
paths = {0: [(0, 0), (1, 0)], 1: [(4, 4), (3, 4), (2, 4), (1, 0)]}
# 期望：t=0,1 没有冲突；机器人的路径结束后不再参与
```

建议至少写 8 个测试，包括空路径/单机器人/三机器人同一格（应产生 3 对顶点冲突）、同向跟随、等待、边冲突、顶点+边同时发生、不同长度。

### 2.3 指标 `metrics.py`

内部函数（由 C 实现，供 `batch_runner.py` 使用）：

```python
def path_waits(path) -> int: ...
def path_turns(path) -> int: ...
def plan_total_turns(plan) -> int: ...
def plan_total_waits(plan) -> int: ...
def validate_path(grid, robot_id, path) -> list[str]: ...
def compute_eval_row(scene, planner_name, grid, plan) -> EvalRow: ...
```

口径（来自总览）：

- 等待步：对 `t = 1..T`，`p[t] == p[t-1]` 计 1 次。
- 转弯：看连续实际移动方向的变化，等待不改变上次方向、不算转弯；第一次移动不算转弯。
- `makespan = max(len(path) - 1)`。
- `total_turns = sum(plan.turn_count.values())`，`total_waits = sum(plan.wait_steps.values())`。
- 除此之外，建议用上面两个纯函数从 `paths` 独立重算并与 `PlanResult.wait_steps/turn_count` 对比；不一致时打印/记录警告，这就是“C 只校验不重算”的落地方式（B 填统计，C 独立校核）。

`EvalRow` 的字段和含义：

| 字段 | 取值说明 |
|---|---|
| `scene` | `crossroad` / `narrow` / `warehouse` |
| `planner` | 与配置名对应，如 `independent_astar`、`cooperative_time`、`cooperative_dual_w1` |
| `conflicts` | `len(detect_conflicts(plan.paths))` |
| `success_rate` | 每个场景固定一组起终点：所有机器人都到达终点且 `conflicts == 0` 取 `1.0`，否则 `0.0` |
| `makespan` | `plan.makespan`（应为 max(len(path)-1)） |
| `total_turns` | 所有机器人转弯数之和 |
| `total_waits` | 所有机器人等待步数之和 |

“成功”不能只看是否有路径：必须同时检查每台机器人路径合法（起点、终点、四邻域、不穿障碍）且冲突数为 0。独立 A* 虽然每台都到达，但有冲突，所以 `success_rate=0.0` 是合理的。

### 2.4 批量评测 `batch_runner.py`

统一命令：

```bash
python batch_runner.py --out results/main_table.csv
python batch_runner.py --out results/ablation_weights.csv --config ablation_configs/ablation.json
```

评测矩阵（最小版）：

| planner 名称 | 调用 | 角色 |
|---|---|---|
| `independent_astar` | A 的 `plan_independent(grid)` | 有冲突的基线 |
| `cooperative_time` | B 的 `plan_cooperative(grid, weights=pure_time, use_resolver=False)` | 纯时间协同基线，应 0 冲突 |
| `cooperative_dual_w1` | B 的 `plan_cooperative(grid, weights=dual_w1, use_resolver=True)` | 主方法 |
| `cooperative_dual_w2`（消融） | B 的 `plan_cooperative(grid, weights=dual_w2, use_resolver=True)` | 权重对比/消融 |

流程：

```text
for scene in [crossroad, narrow, warehouse]:
    grid = load_scene(scene)                 # A 的接口
    for planner_name, planner_fn in planners.items():
        try:
            plan = planner_fn(grid)          # A 或 B 的接口
            events = detect_conflicts(plan.paths)   # 只用 paths，独立检测
            row = EvalRow(scene=scene, planner=planner_name,
                          conflicts=len(events), success_rate=...,
                          makespan=plan.makespan,
                          total_turns=plan_total_turns(plan),
                          total_waits=plan_total_waits(plan))
        except Exception as exc:
            # 记录失败行/失败原因，不能静默吞掉
write_csv(rows, out_path)
```

要求：

- 通过 `from map_loader import load_scene`、`from independent_astar import plan_independent`、`from cooperative_planner import plan_cooperative` 等**导入别人的模块**，不要复制粘贴算法或改别人的文件。
- 同一批场景/起终点对全部规划器完全一致，才能公平比较。
- 输出 CSV 用 `csv.DictWriter` 或 `csv.writer`，表头严格采用 `EvalRow` 字段顺序：`scene,planner,conflicts,success_rate,makespan,total_turns,total_waits`；用 UTF-8，`newline=""`。
- 自动创建父目录：`Path(out).parent.mkdir(parents=True, exist_ok=True)`。
- 结果文件：`results/main_table.csv`、`results/ablation_*.csv` 已在 `.gitignore` 中放行；临时日志放 `results/tmp/`（不入库）。
- 需要给 D 提供主表与真实路径案例对应关系：建议对每个 `(scene,planner)` 可选保存一份真实 `PlanResult` 到 `results/tmp/cases/<scene>_<planner>.json`（用 A 的 `path_io.save_plan`）；如果要入库为正式案例，先找组长确认 `.gitignore` 白名单。不要手工伪造案例。
- 可加 `--config ablation_configs/ablation.json` 读取 2—3 组权重/开关；配置文件名放 `ablation_configs/`，建议 JSON 至少包含名字和权重字段，并确保和 B 的 `CostWeights` 对应。

### 2.5 消融与失败归因

做 2—3 组即可，不要无限调参：

1. `pure_time`（全物理权重 0）vs `dual_w1` vs `dual_w2`：观察 makespan 与总转弯/总等待的变化，画“makespan vs 物理代价”的权衡曲线（数据给 D 画图）。
2. 开关类消融（如果 B 提供开关）：resolver 开/关、转弯惩罚开/关、等待惩罚开/关，各看指标变化。
3. 失败归因：统计冲突事件中 `vertex` 与 `edge` 各占多少；对规划失败案例记录场景、机器人、原因；若做死锁环检测需先定义口径，不能把普通顶点冲突混进去。

所有消融结果写 `results/ablation_*.csv` 并有对应命令可重跑；报告中的数字要能追溯到 CSV。

## 3. 分步骤实现教程

### 第 1 步：进入分支

```bash
cd ~/Desktop/人工智能导论/warehouse-multi-robot
git switch dev
git pull --ff-only
git switch -c feat/C-eval
git push -u origin feat/C-eval
```

如果已有分支用 `git switch feat/C-eval`。确认 `interfaces.py` 有 `ConflictEvent`（`time, robots, type, position`）。

### 第 2 步：先写冲突检测器和测试（不依赖任何人）

检测器不依赖 A/B 的规划实现，可以在它们完成前开发：用自己构造的 `paths` 字典跑通 2.2 的样例。不要等别人！

```bash
python -m unittest discover -s tests -p "test_C_*.py" -v
```

等 A 的 `independent_astar.py` 合入 `dev` 后：

```python
from map_loader import load_scene
from independent_astar import plan_independent
from conflict_detector import detect_conflicts

g = load_scene("crossroad")
plan = plan_independent(g)
events = detect_conflicts(plan.paths)
print(len(events), events[:3])
assert len(events) > 0
```

如果没报出冲突，先检查是不是 A 的地图没有设计交叉/对头，而不是修改检测器放水；与 A 沟通调整场景。

### 第 3 步：实现 `metrics.py` 与独立校核

从路径手算 waits/turns，再比较 `plan.wait_steps`、`plan.turn_count`：

```python
for rid, path in plan.paths.items():
    assert path_waits(path) == plan.wait_steps[rid]
    assert path_turns(path) == plan.turn_count[rid]
```

如果不一致：先在群里告诉 B 具体机器人、路径、你的计算，检查是不是口径不同或实现 bug；由组长裁定口径，不要各自按不同口径改。

### 第 4 步：写 `batch_runner.py`（等 A/B 最小接口可用后）

在 B 尚未就绪时可以先用 mock/单 planners 跑通；B 的接口可用后接入真实模块：

- `from cost_model import CostWeights`（或 B 实际类名）构造权重；
- 调 `plan_cooperative(grid, weights=weights)`；
- 每行调用 `detect_conflicts(plan.paths)`，统计 EvalRow；
- 写 `results/main_table.csv` 并打印每行方便检查。

自测：

```bash
python batch_runner.py --out results/main_table.csv
python -m unittest discover -s tests -p "test_C_*.py" -v
```

检查主表至少 3 场景 × 3 个 planner = 9 行（做消融则更多）；`independent_astar` 在至少 `crossroad`/`narrow` 有冲突；`cooperative_*` 行应为 0 冲突且 success_rate=1.0。如果不对，记录 bug 并找对应负责人。

### 第 5 步：提交与 PR

把代码和最终结果分别提交；`results/tmp/` 不要提交。

```bash
git status
git add conflict_detector.py metrics.py batch_runner.py ablation_configs tests/test_C_*.py
git commit -m "feat(C): 独立冲突检测器、指标与批量评测主表"
git add results/main_table.csv results/ablation_*.csv   # 有最终结果时
git commit -m "results(C): 三类场景主表与权重消融结果"
git fetch origin
git merge origin/dev
git push
```

到 GitHub 提 PR，**base 选 `dev`，compare 选 `feat/C-eval`**。PR 正文写清：

- 冲突检测器的输入输出和两个冲突定义；
- 单元测试命令及通过情况；
- 主表 CSV 行数、独立 A* 冲突数、协同方法是否零冲突；
- 消融配置与运行命令；
- 提醒 D：动画案例来自主表哪些真实行、路径案例 JSON 放在哪里（如已保存）。

## 4. 验收清单

- [ ] `detect_conflicts(paths)` 不读取预约表或 B 的内部对象，只靠路径。
- [ ] 顶点冲突、边冲突、等待被撞、同向跟随、不同长度路径均测试通过。
- [ ] `ConflictEvent` 字段符合接口，`robots` i<j，`time`/`position` 含义与总览一致，结果排序稳定。
- [ ] `metrics.py` 能独立计算等待、转弯、makespan，并能发现与 B 统计的不一致。
- [ ] `batch_runner.py` 使用 A/B 的真实接口，同一批场景和起终点比较多种 planner，生成正确 CSV 表头。
- [ ] `results/main_table.csv` 完整，独立 A* 有冲突，协同 A* 为 0 且路径合法，失败情况有记录。
- [ ] 至少 2—3 组权重消融与冲突类型归因。
- [ ] 只改了自己分支上的负责文件；没有直接改 `interfaces.py`/`run_pipeline.py`/README/.gitignore。
- [ ] 已 push `feat/C-eval` 并提 PR 到 `dev`。

## 5. 与其他成员的接口

- **从 A**：`load_scene(scene)` 得到 `GridMap`；`plan_independent(grid)` 得到 `PlanResult`。
- **从 B**：`plan_cooperative(grid, weights=..., ...)` 得到 `PlanResult`；必要时读取 `decision_log` 作为失败分析参考，但冲突数量只由你的检测器基于 `paths` 计算。
- **给 D**：`results/main_table.csv`（真实行）、可选的案例 `PlanResult` JSON、冲突事件列表、消融结果和图表数据；D 动画中的指标必须与你主表一致。
- **给报告**：负责评测口径、主表、消融、失败归因、统计可信性说明。

## 6. 常见坑

1. **边冲突只写了一个方向**：必须同时满足 `p_i[t] == p_j[t+1]` 和 `p_j[t] == p_i[t+1]`，两条都成立才是对换；只满足一条可能是普通移动/跟随。
2. **`time` 定义不统一**：本组约定边冲突 `time=t` 是交换开始时刻，不是到达时刻；与 D 高亮的时间帧对齐。
3. **用集合去重把不同时间的冲突合并**：冲突事件是列表，每个时间/每对机器人/每种类型单独记录；但同一事件不要重复循环两遍。
4. **路径结束后越界**：用 `t < len(path)` 保护；不要拿最短路径长度截断最长路径。
5. **只返回冲突数不返回事件**：D 需要事件位置做红色高亮，所以必须返回 `ConflictEvent` 列表，数只是 `len()`。
6. **直接引用 B 预约表判断无冲突**：那样无法发现 B 预留/规划实现的 bug；只用路径的独立检测才是验收依据。
7. **CSV 表头/编码错误**：字段顺序照 `EvalRow`；UTF-8、`newline=""`；数字类型正确（`success_rate` 为 float）。
8. **`success_rate` 口径中途乱改**：先按总览定义；改口径要同步组长/报告/D。
9. **结果文件不提交/提交了 tmp**：最终主表/消融表要入库；`results/tmp/` 不入库；不要用 `git add -f` 绕过忽略规则。
10. **手工挑路径做动画**：D 的案例必须来自主表真实评测；保留案例 JSON 与来源（scene/planner/权重）以便追溯。

## 7. 答辩/报告要点

- 为什么需要独立冲突检测器；顶点冲突与边冲突的正式定义、时间下标、例子。
- 指标口径：冲突数、无碰撞到达率、makespan、总转弯、总等待；独立 A* 与协同 A* 的对比意义。
- 主表结果及权重消融的权衡；失败案例归因（顶点/边等）。
- 评测结果如何保证可复现（固定场景、同一起终点、真实 CSV、命令可重跑）。
