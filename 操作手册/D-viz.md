# 成员 D 工作手册：仿真、集成与报告

> **文件用途**：D 的上手与工作手册，说明工作内容、实现步骤、验收清单和答辩要点。
>
> **功能分支**：`feat/D-viz`
>
> **角色定位**：可视化、集成与交付负责人，维护唯一入口 `run_pipeline.py`，把真实算法结果变成对比动画、报告图表和答辩材料。
>
> **负责文件**：`animate.py`、`run_pipeline.py`、`pygame_demo.py`（可选）、`figures/final/`、报告与答辩材料

开始前请先读 [总览与统一约定](README.md) 和仓库根目录 [README.md](../README.md)。动画必须使用真实模块数据，不能手工画路径或修改指标。

## 1. 你要做什么

一句话目标：**让老师一打开 GIF 或现场演示，就能同时看懂“独立 A* 撞在哪里、协同 A* 怎么错开、多花了多少等待/转弯、总完成时间是多少”。**

你同时是集成负责人：通过唯一的 `python run_pipeline.py` 把 A 的地图、B 的规划、C 的检测和评测串起来。别人的模块未完成时，你可以先用 mock 数据推进动画和入口，但最终交付必须是真实数据。

### 1.1 工作内容总表

| 任务 | 具体要做什么 | 产出 | 完成标准 |
|---|---|---|---|
| 必做 1：动画与数据接口 | 定义动画输入的数据接口；用 matplotlib 画静态地图、单帧和逐帧动画；用 mock 路径导出第一张 GIF | `animate.py` 初版、`figures/final/` 第一张 GIF | 能用 mock 数据生成 GIF；标题含冲突数、makespan、等待步；`python run_pipeline.py` 仍正常 |
| 必做 2：真实数据对比动画 | 接入 A/B/C 的真实数据；把独立 A*、纯时间协同、双目标协同并排对比；用 `ConflictEvent` 红色高亮，用 `decision_log` 提示等待/绕路；标题指标与 `results/main_table.csv` 一致 | 真实对比动画/GIF、图表 | 动画案例来自 C 主表真实行；冲突位置/时刻正确；标题数字与主表一致 |
| 必做 3：统一入口 | 完善 `run_pipeline.py` 的命令行参数和调用链，串起加载地图、规划、检测、统计与出图 | `run_pipeline.py` | 一条命令能跑指定场景并出图；默认 smoke 检查仍通过；`--help` 说明清楚 |
| 必做 4：报告与答辩 | 整理报告图表、截图、系统架构图；统稿并核对所有数字；准备“绕路但成功错车”的真实演示案例 | 报告与答辩材料 | 报告数字与 CSV 一致；动画、主表、文字描述能互相追溯 |
| 可选增强 | 用 pygame 做轻量现场演示窗口（正常/等待/冲突颜色、HUD、单步/自动播放） | `pygame_demo.py` | 不影响 matplotlib 主线和报告交付 |

### 1.2 你不负责的内容

- 不实现 A*、预约表、协同规划等算法模块；不要为了让动画好看而改别人的路径或指标。
- 不实现冲突检测器；冲突事件必须来自 C 的 `detect_conflicts`。
- 不修改 `interfaces.py`、根 README、`.gitignore`（找组长）；`run_pipeline.py` 由你维护，但改动接口字段要先说明。
- 主线渲染全部 CPU；不需要 GPU。pygame 是可选，别让它阻塞主线与报告。

## 2. 输入数据与可视化规范

### 2.1 你读取的数据

| 数据 | 来源 | 用途 |
|---|---|---|
| `GridMap`：`width/height/obstacles/starts/goals/scene_type` | A 的 `map_loader.load_scene` | 画网格、障碍、起终点、机器人初末位置 |
| `paths: dict[int, list[tuple[int,int]]]` | A/B 的 `PlanResult.paths` 或 `path_io.load_plan` | 每帧每台机器人的位置 |
| `makespan, wait_steps, turn_count, decision_log` | B 的 `PlanResult` | 标题/HUD 指标、等待/绕路提示 |
| `ConflictEvent`：`time, robots, type, position` | C 的 `conflict_detector.detect_conflicts(plan.paths)` | 冲突帧红色高亮 |
| `EvalRow`（`scene,planner,conflicts,success_rate,makespan,total_turns,total_waits`） | C 的 `results/main_table.csv` | 动画标题/图表对照；动画案例必须对应真实行 |

### 2.2 动画展示规则

- 每帧时刻 `t = 0, 1, ..., makespan`；`paths[rid][t]` 是时刻 `t` 位置。
- 若某机器人路径在 `t` 之前已结束（先到达终点），画面中把它保持在终点并标记为“已完成”；不要再让它参与新的冲突判定或捏造后续路径。
- 颜色建议：
  - 普通机器人：固定颜色（如蓝、橙、绿、紫），标签 `R0/R1/...`；
  - 等待中：黄色描边或圆环（可由连续两帧位置相同判断）；
  - 冲突时刻：红色高亮（顶点冲突高亮该格；边冲突高亮 `event.robots` 两台车/两个格子）；
  - 起点、终点可用空心圆/星形等区分。
- 标题/HUD 至少包含：场景名、planner 名、`conflicts`、`makespan`、`total_waits`（可加 `total_turns`）。数字从主表或同一 `PlanResult` 计算得到，不能手打与数据不一致的固定文字。
- 对比动画建议同一场景下把 `independent_astar`、`cooperative_time`、`cooperative_dual_w1` 并排（同一帧同步 `t`），让“独立 A* 在路口相撞，协同 A* 错开”一眼可见。
- 最终文件放 `figures/final/`，建议命名如 `crossroad_comparison.gif`、`narrow_wait_vs_detour.gif`、`warehouse_comparison.gif`。中间帧/临时图片放 `figures/tmp/`（已被忽略）。
- 绘图时先使用 matplotlib 的 `Agg` 后端（`matplotlib.use("Agg")`）保证服务器/无界面环境也能导出；中文字体警告可设置 Microsoft YaHei/SimHei，或标题用英文以避免乱码。

### 2.3 `run_pipeline.py` 唯一入口

当前 `run_pipeline.py` 只有 `mock_map()`、`mock_plan()` 和打印 `pipeline mock OK`。你要在保持原默认行为可用的前提下扩展它：

先设计 CLI/函数结构：

```bash
python run_pipeline.py                         # 保持最简自检，输出 pipeline mock OK
python run_pipeline.py --scene crossroad --planner independent --animate
python run_pipeline.py --scene narrow --planner cooperative_dual_w1 --animate
python run_pipeline.py --batch                 # 可选：调用 C 的 batch_runner
```

内部流程可按数据流组织：

```text
load_scene(scene)                    # A
    -> plan_independent(grid)       # A 基线
       或 plan_cooperative(grid, …) # B 的方法
    -> detect_conflicts(plan.paths) # C 的独立检测
    -> 统计 / 读取主表行             # C 的 metrics 或 results/main_table.csv
    -> animate_comparison(...)      # 你的 matplotlib
```

注意：

- 别人的接口可能尚未合入 `dev`；可以用 `try/except ImportError` 或“模块未就绪时先使用 mock”的提示，但最终版应该直接调用真实模块并报错清晰。
- 不复制粘贴算法到 `run_pipeline.py`；你只是编排调用。
- 你可以改 `run_pipeline.py`，但 `interfaces.py` 归组长；需要新字段时在群里说。
- 如要增加保存案例 JSON 的命令行开关，和 C 约定路径；临时案例放 `results/tmp/`（已被忽略），要入库的最终案例先找组长确认白名单。

## 3. 分步骤实现教程

### 第 1 步：建分支并跑通现有骨架

```bash
cd ~/Desktop/人工智能导论/warehouse-multi-robot
git switch dev
git pull --ff-only
git switch -c feat/D-viz
git push -u origin feat/D-viz
```

如果已有分支用 `git switch feat/D-viz`。先运行：

```bash
python run_pipeline.py
```

确认能看到 `pipeline mock OK`，再看现有 `interfaces.py` 与 `mock_map/mock_plan` 的假数据。

### 第 2 步：先写最小的 `animate.py`，用 mock 数据画起来

推荐结构（只示意，名称可按自己实现调整）：

```python
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

def draw_frame(ax, grid, paths, t, conflicts=None, title=""):
    """清空/重画一帧：障碍格、起点终点、每台机器人在时刻 t 的位置、
       若该时刻有冲突则红色高亮。"""

def animate_comparison(grid, plans_by_name, conflicts_by_name,
                       eval_rows_by_name, out_path,
                       interval_ms=500):
    """plans_by_name: {"独立A*": PlanResult, "纯时间协同": PlanResult, ...}
       并排子图共享 t，保存 GIF 到 out_path。"""
```

实现顺序：

1. 先只画静态地图：白底网格、黑色障碍、起点/终点标记。
2. 再画第 `t=0` 帧的所有机器人圆形/散点与 `R0/R1` 标签，保存一帧 PNG 检查位置正确。
3. 写 `draw_frame`，用 `FuncAnimation(fig, update, frames=range(makespan+1), interval=500)` + `PillowWriter(fps=2)` 保存到 `figures/final/` 的 GIF。
4. 标题加上场景、planner、冲突数、makespan、等待步；真实模块未就绪时这些数据可来自 mock。
5. 在 `run_pipeline.py` 增加 `--animate` 路径：先用 mock 生成 `figures/final/mock_demo.gif` 证明管线通了；但最终交付的动画要用真实场景。

最小验证代码：

```bash
python -c "import matplotlib; print(matplotlib.__version__)"
python run_pipeline.py --animate        # 或你设计的等价命令
```

打开生成的 GIF 或报告文件确认：帧数 = makespan+1、起点/终点位置正确、没有坐标翻转/移位。

### 第 3 步：接入 C 的冲突事件和 B 的决策日志

真实数据到位后：

1. 对每个 `plan` 调 `events = detect_conflicts(plan.paths)`；不要自己写另一套判定，也不要改 C 的事件。
2. 按 `event.time` 在对应帧把冲突格/冲突机器人标红。顶点冲突在 `event.position` 的格子画红框/红色闪光；边冲突可把两台车所在的两个格子高亮，并显示“swap at t -> t+1”。
3. 读取 `plan.decision_log`，字段固定为总览 3.7 的 `time`, `with_robot`, `position`, `wait_option_cost`, `detour_option_cost`, `chosen`, `reason`；在有决策的帧旁显示 `wait vs detour: chose detour` 之类的提示，数值用日志原值。
4. 动画标题里的 `conflicts` 等数字要与 C 的 `results/main_table.csv` 对应行一致；建议从主表读 `EvalRow` 并用它驱动标题，再断言与本次 `plan` 计算结果一致。

### 第 4 步：接成真正的一键入口

A/B/C 的模块合入后，把 `run_pipeline.py` 改为：输入 `--scene`、`--planner`（或 `--compare`），调用真实模块，输出 GIF、打印指标，并可选把对应主表行打印出来。`run_pipeline.py` 默认的 smoke 测试保持简单可运行。

建议 `--help` 写清楚每个选项和输出文件位置，其他组员/老师可照 README 或 `--help` 复现。

### 第 5 步：pygame 演示（可选，别优先于报告）

如果时间有余，做 `pygame_demo.py`：

- 功能：读真实 `GridMap` + `PlanResult` + `ConflictEvent`；每帧显示当前 t；空格暂停/继续，左右键单步，主循环可自动播放；ESC 退出。
- HUD：当前时间、冲突计数、已完成机器人数量、场景/planner 指标（来自主表行）。
- 机器人颜色区分正常/等待/冲突，冲突时闪红；可用 `decision_log` 在侧边显示等待/绕路选择。
- 保持独立脚本，运行 `python pygame_demo.py --help` 可看用法；即使不装 pygame 也不能影响 matplotlib 主线和 `run_pipeline.py`。
- 绝不为了现场效果手工改路径或指标；演示案例必须是 C 主表真实行。

### 第 6 步：报告与答辩材料整合

建议报告目录：

1. 题目、小组分工与各自贡献；
2. 问题定义与三类场景（A 提供）；
3. 系统架构与数据流（你画一张图：A -> B -> C -> D）；
4. 算法：独立 A*（A 写）、预约表/时空 A*/双目标代价/等待 vs 绕路（B 写）；
5. 独立冲突检测定义与评测口径（C 写）；
6. 实验设置、主表、权重消融、失败案例（C 提供表和归因）；
7. 动画截图/现场演示说明：说明动画来自哪条主表真实行、对应 GIF 或路径案例文件；
8. 局限性与分工/收获。

统稿时核对：

- 报告里每个数字与 `results/main_table.csv`/`ablation_*.csv` 一致；
- GIF/截图对应同一个场景与 planner，不把独立 A* 的画面标成协同结果；
- 明确写“主线用 CPU，无强制 GPU 环节；学习型增强/ pygame 可选且是否实现”；
- 说明参考的开源资源与自写代码边界，不把开源代码说成全部原创。

### 第 7 步：提交、推送、提 PR

```bash
git status
git add animate.py run_pipeline.py pygame_demo.py figures/final
git commit -m "feat(D): 完成对比动画与统一运行入口"
git fetch origin
git merge origin/dev
git push
```

（报告文件如放仓库，按组长约定目录与忽略规则提交；GIF/最终图放 `figures/final/`，中间帧不要提交。）

到 GitHub 提 PR，**base 选 `dev`，compare 选 `feat/D-viz`**。PR 正文写：命令、输入、输出文件、对应的主表真实行、指标核对结果；提醒大家如何用 `--help` 复现。

## 4. 验收清单

- [ ] `python run_pipeline.py` 默认 smoke 仍能运行，不破坏别人的测试。
- [ ] `animate.py` 能仅用 `GridMap`/`PlanResult`/`ConflictEvent` 等真实数据生成 GIF；不需要手工干预路径。
- [ ] 至少一张 mock 数据 GIF 和最终三类场景的真实对比 GIF；若真实场景只能先完成一部分，至少保证 1—2 个核心场景并如实说明。
- [ ] 动画标题/HUD 包含 conflicts、makespan、等待步；数字与 C 的 `results/main_table.csv` 对应行一致。
- [ ] 独立 A* 的冲突帧被红色高亮；协同方法无冲突时标题冲突数为 0；边冲突位置/时刻符合总览约定。
- [ ] `decision_log` 非空时，动画/窗口显示所选等待/绕路、代价与 `reason`；为空时正常显示无决策，不能崩。
- [ ] 输出的最终 GIF、图表只放 `figures/final/`；临时帧放 `figures/tmp/` 未提交。
- [ ] 只改了自己分支上的负责文件；未直接改 `interfaces.py`、README、.gitignore。
- [ ] 已 push `feat/D-viz` 并提 PR 到 `dev`。
- [ ] pygame 可选完成，不阻塞主线；报告与答辩材料已统稿并核对数字。

## 5. 与其他成员的接口

- **从 A**：`load_scene(scene)` 的 `GridMap` 用于画地图/起点终点。
- **从 B**：`plan_cooperative(grid, weights=...)` 的 `PlanResult`：paths 用于画面，decision_log 用于提示，wait_steps/turn_count/makespan 用于标题/HUD。
- **从 C**：`detect_conflicts(plan.paths)` 的 `ConflictEvent` 用于红色高亮；`results/main_table.csv` 的 `EvalRow` 用于标题/图表；需要真实案例 JSON 时和 C 约定输出路径。
- `decision_log` 等接口字段已由总览第 3 节固定；如确需新增字段，由组长统一修订总览和 `interfaces.py`，你按最新约定读取，并对空决策日志做兼容。

## 6. 常见坑

1. **坐标上下颠倒**：matplotlib 默认 y 轴向上；地图约定 y 向下，可用 `ax.set_ylim(grid.height - 0.5, -0.5)` 或统一 `imshow(origin="upper")`，用起点/终点检查。
2. **帧数与 makespan 差一**：`makespan=T` 时帧是 `0..T` 共 `T+1` 帧；不要用 `range(makespan)` 漏掉最后一帧。
3. **机器人提前到达后索引越界**：对 `t >= len(path)` 保持在终点/标记完成，不要继续索引路径或误把等待算进去。
4. **边冲突高亮错帧**：`time=t` 是交换开始时刻，红色高亮应覆盖 `t` 与/或 `t+1` 的动作；和 C 的定义对齐，不要高亮错位。
5. **手打标题数字**：一定要从主表/PlanResult 读，否则动画和 CSV 容易不一致，答辩时无法追溯。
6. **中文字体缺失**：matplotlib 可能报字体警告/方框；可设置 `plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]`，或动画标题用英文、报告里用中文说明。
7. **GIF 太大**：地图小、帧率低（2 fps 左右）、只保存最终图；中间帧放 `figures/tmp/` 不入库。
8. **pygame 阻塞主线**：先完成 matplotlib + 一键入口 + 报告，再考虑 pygame；没有 pygame 也不影响本组验收。
9. **改了别人模块**：只调用，不要复制或修改 A/B/C 的算法；接口有问题群里协调。
10. **报告数字对不上**：动画/图表/CSV 三处必须同源，提交前用脚本或人工逐项核对。

## 7. 答辩/报告要点

- 用一张真实对比 GIF 讲清楚：独立 A* 为什么撞（只看自己最短路）；协同 A* 怎么避（时间维预约、等待/绕路）；双目标代价改变了什么；C 的检测器如何证明无碰撞。
- 展示一个真实的主表行：场景、planner、conflicts、success_rate、makespan、turns、waits 与动画标题一致。
- 现场备选：先放已生成的 GIF（保证能展示），有余力再开 pygame 交互窗口。
- 报告结构、系统架构、图表、截图、失败案例与局限性由你统稿，但各算法的技术细节请对应负责人提供与确认。
