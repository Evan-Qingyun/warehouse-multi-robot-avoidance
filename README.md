# 仓储多机器人协同避碰系统

课程自主实验项目（四人组）：以独立 A* 为基线，实现带时间预约的协同 A*，引入“时间—物理代价”双目标代价与“等待 vs 绕路”冲突决策，并完成独立冲突检测、批量评测和对比仿真。

主线算法与仿真全部在 CPU 上运行；学习型权重/学习型冲突决策只是可选增强，不是本阶段的必做内容。

## 文件清单与用途

当前仓库的文件及用途如下；A/B/C/D 的算法模块会在对应成员开发时新增。

| 文件 | 用途 |
|---|---|
| [`.gitignore`](.gitignore) | Git 忽略规则：忽略 Python 缓存、虚拟环境和临时输出，只放行最终主表、消融表与最终图表。 |
| [`README.md`](README.md) | 项目总说明：项目目标、分支约定、文件归属、GitHub 协作流程、运行方法与文件清单。 |
| [`interfaces.py`](interfaces.py) | 公共数据接口：定义 `GridMap`、`PlanResult`、`ConflictEvent`、`EvalRow` 四个共享数据结构。 |
| [`run_pipeline.py`](run_pipeline.py) | 项目统一运行入口：当前为 mock 自检骨架，之后由 D 扩展为真实模块的串联入口。 |
| [`results/README.md`](results/README.md) | 实验结果目录说明：主表、消融表的命名、字段与提交约定。 |
| [`figures/README.md`](figures/README.md) | 图表目录说明：最终动画/图片与中间渲染文件的存放约定。 |
| [`操作手册/README.md`](操作手册/README.md) | 操作手册总入口：四人分工索引、全组统一约定、任务依赖与 Git 协作教程。 |
| [`操作手册/A-map.md`](操作手册/A-map.md) | A 的工作手册：地图与独立 A* 的工作内容、实现步骤、验收清单与答辩要点。 |
| [`操作手册/B-planner.md`](操作手册/B-planner.md) | B 的工作手册：预约表、Space-Time A*、双目标代价与等待/绕路决策的教程。 |
| [`操作手册/C-eval.md`](操作手册/C-eval.md) | C 的工作手册：独立冲突检测、指标统计、批量评测与消融的教程。 |
| [`操作手册/D-viz.md`](操作手册/D-viz.md) | D 的工作手册：对比动画、统一入口、可选 pygame 演示与报告整合教程。 |

## 1. 分支约定

| 分支 | 用途 | 规则 |
|---|---|---|
| `main` | 已验收的稳定版本 | 仅组长通过 PR 合并；组员不直接推送 |
| `dev` | 集成分支 | 各成员通过 PR 合入；阶段完成后做集成检查 |
| `feat/A-map` | A 的功能分支 | A 使用 |
| `feat/B-planner` | B 的功能分支 | B 使用 |
| `feat/C-eval` | C 的功能分支 | C 使用 |
| `feat/D-viz` | D 的功能分支 | D 使用 |

## 2. 文件归属

| 成员 | 功能分支 | 负责的文件/目录 |
|---|---|---|
| A（地图与独立 A* 基线） | `feat/A-map` | `map_loader.py`、`independent_astar.py`、`path_io.py`、`data/scenes/` |
| B（协同 A* 与双目标代价） | `feat/B-planner` | `reservation_table.py`、`space_time_astar.py`、`cooperative_planner.py`、`cost_model.py`、`conflict_resolver.py` |
| C（独立冲突检测与批量评测） | `feat/C-eval` | `conflict_detector.py`、`batch_runner.py`、`metrics.py`、消融配置、`results/main_table.csv`、`results/ablation_*.csv` |
| D（仿真、集成与报告） | `feat/D-viz` | `animate.py`、`run_pipeline.py`、`pygame_demo.py`、`figures/final/`、报告与答辩材料 |

公共文件约定：

- `interfaces.py`、`README.md`、`.gitignore` 由组长统一维护。接口字段需要调整时先在群里确认，由组长修改后大家再合并。
- `run_pipeline.py` 是唯一集成入口，由 D 维护；A/B/C 不直接修改，需要调整入口时找 D。
- 只修改自己负责的文件；需要改动别人的模块时先沟通，不要顺手重构。

## 3. 成员首次接入

组长先把另外 3 位成员加为 Collaborator（设置 → Collaborators → Add people，权限 Write）。组员接受邀请后执行（不需要 Fork）：

```bash
git clone https://github.com/Evan-Qingyun/warehouse-multi-robot-avoidance.git
cd warehouse-multi-robot-avoidance
git config user.name "你的GitHub用户名"
git config user.email "你的GitHub注册邮箱"
git switch dev
git switch -c feat/A-map
git push -u origin feat/A-map
```

B/C/D 分别把 `feat/A-map` 换成 `feat/B-planner`、`feat/C-eval`、`feat/D-viz`。

## 4. 日常开发循环

```bash
# 1. 确认自己在自己的功能分支
git switch feat/A-map

# 2. 编写并测试自己负责的模块

# 3. 检查并提交，只添加自己的文件
git status
git add map_loader.py independent_astar.py path_io.py data/scenes
git commit -m "feat(A): 完成三类场景与独立A*"

# 4. 推送到远程前，先合并 dev 的最新进展
git fetch origin
git merge origin/dev
git push
```

建议每完成一个小模块就提交并推送一次，不要攒到最后一天。提交信息可以使用 `feat(A): ...`、`fix(B): ...`、`test(C): ...`；文档修改直接用中文说明，如 `补充操作手册`。

## 5. 用 Pull Request 合并

1. 在 GitHub 打开仓库 → **Pull requests** → **New pull request**。
2. **base 选 `dev`，compare 选自己的功能分支**（例如 `dev ← feat/A-map`）。
3. 写清本次完成的内容、运行验证的方式，请组长或其他成员审阅。
4. 组长确认后点击 Merge。合并后成员同步 `dev`：

```bash
git switch dev
git pull --ff-only
git switch feat/A-map
git merge origin/dev
git push
```

## 6. 协作纪律

- 不直接修改或推送 `main`、`dev`；不 force push。
- 每次开始开发前和 push 前先 `git fetch origin` 并合入 `origin/dev`，减少集中冲突。
- 不在群里只说“我推了”，提交 PR 时写清改了什么、怎么验证。
- 不提交虚拟环境、模型权重、大数据集、密钥或 `.env`。
- 阶段集成：各成员把完成的 PR 合入 `dev` → 全组跑统一入口与评测 → 验收通过后由组长把 `dev` 合入 `main`。

## 7. 结果与图表约定

- C 的最终主表放 `results/main_table.csv`，消融表放 `results/ablation_*.csv`；说明见 `results/README.md`。
- D 的最终动画/GIF 和报告用图放 `figures/final/`；说明见 `figures/README.md`。
- 中间产物放 `results/tmp/` 或 `figures/tmp/`，这些目录已被忽略。不要把渲染的逐帧图片全部提交。

## 8. 运行

```bash
python run_pipeline.py
```

当前为 mock 骨架，正常输出 `pipeline mock OK`。

## 9. 操作手册

每位成员的工作内容、分步骤教程、验收清单和答辩要点见 [`操作手册/`](操作手册/README.md)：

- 全组统一技术约定已由组长确认（v1.0，2026-12-23），见[操作手册第 3 节](操作手册/README.md#3-全组统一技术约定已确定必须执行)
- [操作手册总览与全组统一约定](操作手册/README.md)
- [A：地图与独立 A* 基线](操作手册/A-map.md)
- [B：协同 A* 与双目标代价](操作手册/B-planner.md)
- [C：独立冲突检测与批量评测](操作手册/C-eval.md)
- [D：仿真、集成与报告](操作手册/D-viz.md)
