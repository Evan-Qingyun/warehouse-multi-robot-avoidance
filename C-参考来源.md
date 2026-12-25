# C 评测模块：参考的开源代码与验证方法

> 文件用途：说明 C 的评测代码参考过哪些开源实现、借鉴了什么、如何验证。所有代码均为本项目独立编写的 Python 标准库实现，没有复制上游源码，也没有把任何开源库作为运行时依赖。

## 1. 参考的开源项目

### 1.1 openplan-labs/pymapf（MIT License）

- 仓库：<https://github.com/openplan-labs/pymapf>
- 本次查阅版本：`main` 分支提交 `0d9cc52997624840163afd1c7523832a04bf3b74`（2026-12-20）
- 参考内容：
  - `pymapf/core/solver.py`：`find_first_conflict` 对顶点冲突（同刻同格）和边冲突（一步内两车对换）的分类；`Solution.violations` 对起终点、合法移动、障碍和冲突的完整校验思路；`makespan` 由各路径到达时刻取最大值。
  - `pymapf/benchmark.py`：`RunResult` 的结果字段组织、`BenchmarkReport.success_rate` 的成功率计算、`to_csv` 用固定表头输出 CSV 的 benchmark 组织方式。
  - `pymapf/centralized/cooperative_astar/agent.py`：`in_conflict` 中“目标顶点被占”和“与另一台机器人迎面对换”的判定思路。
- 本项目落地：`conflict_detector.detect_conflicts`、`metrics.validate_plan`、`metrics.compute_eval_row`、`batch_runner.write_eval_csv`。
- 按本项目《操作手册》第 3 节做的口径调整（不是照搬）：
  - 本项目路径在终点结束，之后不再参与冲突判定；pymapf 的部分实现会让已到达的智能体继续停在终点。
  - 本项目边冲突 `time` 记为交换开始时刻 `t`，`robots` 固定 `i < j`，`position` 固定记 `p_i[t]`。
  - 本项目增加了 `total_turns`、`total_waits`、独立的等待/转弯/启停口径和 `decision_log` 相关约定。

### 1.2 gdalle/MultiAgentPathFinding.jl（MIT License）

- 仓库：<https://github.com/gdalle/MultiAgentPathFinding.jl>
- 本次查阅版本：`main` 分支提交 `18a5392a84dd771a1200e3be2be378d53a0362c5`（2026-09-22）
- 参考文件：`src/structs/feasibility.jl` 中的 `find_conflict`、`is_individually_feasible`、`is_collectively_feasible`、`is_feasible`。
- 参考内容：把“单条路径本身是否合法”（起点、终点、图/边界上的合法移动）和“多个路径放在一起是否冲突”分开检查的两层思路；`VertexConflict` / `EdgeConflict` 的时间、机器人和位置字段组织。
- 本项目落地：`metrics.validate_path` 检查单条路径合法性，`conflict_detector.detect_conflicts` 单独检查集体冲突；测试也按“合法路径才谈冲突”的分层组织。

### 1.3 口径背景（论文，不是代码）

- Stern, R.; Sturtevant, N. R.; Felner, A.; Koenig, S.; Ma, H.; Walker, T. T.; Li, J.; Atzmon, D.; Cohen, L.; Kumar, T. K. S.; Barták, R.; Boyarski, E. 2019. *Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks*. SoCS 2019. DOI: <https://doi.org/10.1609/socs.v10i1.18510>
- 仅用于核对顶点冲突、边冲突、makespan 等 MAPF 标准定义；最终数值口径仍以本项目《操作手册》第 3 节为准。

## 2. 本项目实现边界

- 新增代码只属于 C：`conflict_detector.py`、`metrics.py`、`batch_runner.py`、`ablation_configs/`、`tests/test_C_*.py`。
- `batch_runner.py` 通过公共接口调用 A 的 `map_loader.load_scene` / `independent_astar.plan_independent` 和 B 的 `cost_model.CostWeights` / `cooperative_planner.plan_cooperative`；C 不复制或改写 A/B 的规划算法。
- 冲突数只由 `detect_conflicts(paths)` 根据最终路径计算，不读取 B 的预约表；主表还检查 `PlanResult` 的 makespan、等待/转弯统计和路径合法性。

## 3. 怎么验证检查

在仓库根目录，使用项目约定的 Python 3.12+ 环境：

```bash
# 1) C 的单元测试（不需要 A/B 模块，20 项）
python -m unittest discover -s tests -p "test_C_*.py" -v

# 2) 查看批量入口参数
python batch_runner.py --help

# 3) A/B 模块合入后，生成真实主表（3 场景 × 3 规划器 = 9 行）
python batch_runner.py --out results/main_table.csv

# 4) 生成权重消融表（3 场景 × cooperative_time / dual_w1 / dual_w2 = 9 行）
python batch_runner.py --out results/ablation_weights.csv --config ablation_configs/ablation.json
```

检查要点：

- 单元测试应全部通过（`Ran 20 tests ... OK`）。
- 主表的表头应精确为：`scene,planner,conflicts,success_rate,makespan,total_turns,total_waits`。
- 主表应包含 `crossroad`、`narrow`、`warehouse` 三个场景以及 `independent_astar`、`cooperative_time`、`cooperative_dual_w1` 三个规划器。
- `independent_astar` 在冲突场景应出现 `conflicts > 0` 且 `success_rate = 0.0`；协同规划合法时应 `conflicts = 0` 且 `success_rate = 1.0`。
- 运行时生成的 `results/tmp/main_table_report.json`（或指定 `--report`）记录了失败项、校核警告和 vertex/edge 冲突类型分布，用于失败归因。
- 如果 A/B 文件还没有合入 `dev`，第 3、4 步会明确提示缺少哪个模块并退出（退出码 2），不会伪造结果。
