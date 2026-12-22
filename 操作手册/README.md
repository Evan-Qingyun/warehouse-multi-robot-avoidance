# 操作手册

仓储多机器人协同避碰系统 · 四人分工、工作步骤与教程

> **文件用途**：作为操作手册的总入口，汇总四位成员的职责、全组统一约定、任务依赖顺序和 Git 协作流程。

本目录把项目中四位成员的工作内容、工作步骤和上手教程分别整理成了可以直接转发的手册：

| 成员 | 角色 | 独立手册 | 功能分支 | 主要产出 |
|---|---|---|---|---|
| A | 地图与独立 A* 基线 | [A-map.md](A-map.md) | `feat/A-map` | `map_loader.py`、`independent_astar.py`、`path_io.py`、`data/scenes/` |
| B | 协同 A* 与双目标代价 | [B-planner.md](B-planner.md) | `feat/B-planner` | `reservation_table.py`、`space_time_astar.py`、`cooperative_planner.py`、`cost_model.py`、`conflict_resolver.py` |
| C | 独立冲突检测与批量评测 | [C-eval.md](C-eval.md) | `feat/C-eval` | `conflict_detector.py`、`batch_runner.py`、`metrics.py`、消融配置、实验主表 |
| D | 仿真、集成与报告 | [D-viz.md](D-viz.md) | `feat/D-viz` | `animate.py`、`run_pipeline.py`、`pygame_demo.py`、`figures/final/`、报告与答辩材料 |

> 项目分支规则、文件归属和 Pull Request 流程以仓库根目录的 [README.md](../README.md) 为准。本目录重点回答三个问题：**我负责什么、按什么步骤做、做成什么样算完成。**

## 1. 项目主线

项目题目：**仓储多机器人协同避碰——时间—物理代价双目标协同 A* 与冲突决策**。

```text
A：GridMap 三类场景 + 独立 A* 基线
            │
            ├──────────────┐
            ▼              ▼
B：预约表 + Space-Time A* + 双目标代价 + 等待/绕路决策
            │
            ▼
C：独立冲突检测 + 批量评测 + 主表/消融/失败归因
            │
            ▼
D：matplotlib 对比动画/GIF + 统一入口 + 报告与答辩
```

- **A** 的独立 A* 每辆车只考虑静态障碍，不考虑其他机器人，因此会产生冲突；这份“独立基线”正是 B 的协同规划和 C 的评测要对比的对象。
- **B** 在 A 的地图和基线上加入时间维度、预约表和物理代价，生成协同路径与决策日志。
- **C** 不依赖 B 的内部状态，只看最终路径就能独立检测冲突并统计指标，负责让实验可信。
- **D** 只使用真实模块产生的数据来做动画、集成和交付，不能手工画路径或改数字。

主线算法与仿真全部在 CPU 上运行；pygame、学习型权重/冲突决策只是可选增强，若精力有限，优先保证主线闭环。

## 2. 当前起点（2026-12-22）

已完成：

- 远程仓库已建立 `main` 与 `dev` 两个分支，`dev` 上包含协作流程说明；
- [interfaces.py](../interfaces.py) 已定义 `GridMap`、`PlanResult`、`ConflictEvent`、`EvalRow`；
- `run_pipeline.py` 有可运行的 mock 骨架，`python run_pipeline.py` 输出 `pipeline mock OK`；
- `.gitignore` 已调整为只放行最终实验主表、消融表和 `figures/final/` 下的最终图。

尚未完成：

- A/B/C/D 四个角色的真实业务模块（当前只有接口和 mock）；
- `dev` 之外的三位组员功能分支；
- 一次真正由各模块串起来的协同规划、冲突检测、评测表和对比动画。

## 3. 全组统一技术约定（开工前请组长带大家确认）

下面这些约定会同时出现在四个模块中，**写代码前务必统一**。如有调整，由组长统一更新本文件和 `interfaces.py`。

### 3.1 地图与坐标

- 坐标写作 `(x, y)`：`x` 从左到右 `0..width-1`，`y` 从上到下 `0..height-1`。
- 采用**四邻域**移动：上、下、左、右各一格，每步耗时为 1；等待也占一个时间步。
- 障碍物、起点、终点都在地图范围内；起点、终点不能是障碍。`starts`、`goals` 的键是机器人编号，建议为 `0..n-1`。
- 允许等待：在下一时刻仍停留在同一格，路径中用重复坐标表示。

### 3.2 路径与时间

- 机器人 `i` 的路径是一个坐标列表 `p_i = [p_i[0], p_i[1], ..., p_i[T]]`，列表下标就是时刻，`p_i[t]` 表示机器人在时刻 `t` 的位置。
- `t = 0` 时位于起点：`p_i[0] == starts[i]`；最后一个元素必须是终点：`p_i[-1] == goals[i]`。
- 到达时刻 `arrival_time_i = len(p_i) - 1`；**`makespan = max(arrival_time_i)`**。
- 路径长度和 `makespan` 不是一回事：长度为 5 的路径从 `t=0` 到 `t=4`，到达时刻是 4。当前旧 mock 里 `makespan=5` 只是占位，真实实现以本约定为准。
- 到达终点后路径结束，之后的时刻不再参与冲突检测（视为已离场/完成）。因此不同机器人的路径长度可以不同。

### 3.3 等待数、转弯数

- **等待步**：对 `t = 1..T`，若 `p[t] == p[t-1]` 记 1 步等待。
- **转弯数**：看连续的实际移动方向；本次移动方向与上一次实际移动方向不同记 1 次转弯。等待不改变“上一次移动方向”，也不算转弯。机器人启动后的第一次移动不算转弯。
- B 负责在 `PlanResult.wait_steps`、`PlanResult.turn_count` 中填写；C 在 `metrics.py` 中用同一口径独立校验。

### 3.4 冲突定义

对两个不同机器人 `i < j`：

- **顶点冲突 `vertex`**：某个时刻 `t`，`p_i[t] == p_j[t]`（同一时刻同一格，包括一个等待另一个走进来的情况）。
- **边冲突 `edge`**：某一步 `t -> t+1`，两车迎面对换位置，即 `p_i[t] == p_j[t+1]` 且 `p_j[t] == p_i[t+1]`。
- 同方向跟随（前车离开、后车进入它刚离开的格子）不算边冲突；但如果在整数时刻同格，仍按顶点冲突处理。
- `ConflictEvent.time`：顶点冲突记为共处的时刻 `t`；边冲突记为交换开始的时刻 `t`（发生在 `t -> t+1` 这一步）。`robots` 统一使用 `i < j` 的顺序；边冲突的 `position` 记为 `p_i[t]`。
- 每条冲突事件单独记录，按 `(time, robots, type)` 排序，避免同一对机器人、同一时刻重复计数。

### 3.5 推荐函数接口（第一次组会确认并写进各模块）

```python
# A
def load_scene(name_or_path: str) -> GridMap: ...
def plan_independent(grid: GridMap) -> PlanResult: ...

# B
def plan_cooperative(grid: GridMap, weights: CostWeights, priority: list[int] | None = None) -> PlanResult: ...

# C
def detect_conflicts(paths: dict[int, list[tuple[int, int]]]) -> list[ConflictEvent]: ...
```

如果实现时需要调整签名，B/C/D 在群里说明，由组长确认后再改公共约定；不要各自悄悄改。

### 3.6 `EvalRow` 主表字段

| 字段 | 含义 |
|---|---|
| `scene` | 场景名：`crossroad` / `narrow` / `warehouse` |
| `planner` | 规划器名称，例如 `independent_astar`、`cooperative_time`、`cooperative_dual_w1` |
| `conflicts` | 独立冲突检测器报出的冲突事件总数 |
| `success_rate` | 当前每个场景先固定一组起终点，取 `1.0`（所有机器人到达终点且无冲突）或 `0.0`；扩展多轮后取“全部机器人无冲突到达”的轮次比例 |
| `makespan` | 本行规划结果的 makespan |
| `total_turns` | 所有机器人转弯数之和 |
| `total_waits` | 所有机器人等待步数之和 |

## 4. 任务依赖与协作顺序

按任务之间的依赖关系推进：

1. **开工准备**：组长加 Collaborator；每人从 `dev` 建自己的 `feat/*` 分支，并确认第 3 节约定。
2. **先完成互不阻塞的基础任务**：
   - A：地图格式 + 一张最小场景，再补齐三类场景和独立 A*；
   - B：预约表、单机器人 Space-Time A*、固定优先级协同 A*；
   - C：冲突检测器的纯路径版本与合成路径单测，再对 A 的真实路径运行；
   - D：用 mock 数据画第一帧/第一张 GIF，再接入 `PlanResult`、`ConflictEvent`。
3. **接口就绪后联调**：C 对独立 A* 路径报出冲突、对协同 A* 验证零冲突；D 把动画数据源换成真实模块和主表。
4. **集成交付检查**：各人 push 并提 PR → 组长合入 `dev` → 全组拉最新 `dev`，运行 `python run_pipeline.py` 与最小演示；确认“独立 A* 会被 C 报冲突、协同 A* 应无冲突、动画来自真实数据”。

## 5. 开发时的 Git 口令（简版）

```bash
# 开始前
git switch feat/A-map        # 换成自己的分支
git fetch origin
git merge origin/dev

# 完成一小步
git status
git add <只添加自己负责的文件>
git commit -m "feat(A): 完成地图加载器"
git push
```

然后到 GitHub 发起 PR：**base 选 `dev`，compare 选自己的分支**。详细教程和提交信息模板见各成员手册的“提交、推送、提 PR”步骤以及根目录 [README.md](../README.md)。

## 6. 遇到网络问题

如果 `git push` 报 `Recv failure: Connection was reset` 或连不上 `github.com:443`：

1. 每个组员生成自己的 SSH 密钥：`ssh-keygen -t ed25519 -C "你的GitHub邮箱"`；
2. 把 `~/.ssh/id_ed25519.pub` 的公钥添加到 GitHub（Settings → SSH and GPG keys → New SSH key）；
3. 把远程改成 SSH over 443：

```bash
git remote set-url origin ssh://git@ssh.github.com:443/Evan-Qingyun/warehouse-multi-robot-avoidance.git
ssh -T -p 443 git@ssh.github.com
git push -u origin <自己的分支>
```

只分享 `.pub` 公钥，绝不能把私钥发给别人或写进仓库。

## 7. 交付优先级（精力有限时按此保底）

1. **必须完成**：A 的三类场景与独立 A*、B 的预约协同 A* 与双目标代价、C 的冲突检测与主表、D 的对比动画与统一入口；
2. **应该完成**：等待 vs 绕路决策日志、2—3 组权重消融、失败归因；
3. **可选加分**：公开 MovingAI 地图、pygame 交互演示、学习型权重/冲突决策。

无论做到哪一步，最终报告都要写清楚：哪些是自己实现的、哪些是开源参考、主线算法的边界在哪里；不能把调用的开源库说成自己的原创。
