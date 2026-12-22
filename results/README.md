# results

> **文件用途**：说明 `results/` 目录要交付哪些实验结果，以及主表、消融表的命名和字段约定。

这里存放 C 负责的、经过验证且可复现的最终实验结果。

- `main_table.csv`：独立 A*、纯时间协同 A*、双目标协同 A* 在各类场景上的主表。字段以 `interfaces.EvalRow` 为基础：`scene, planner, conflicts, success_rate, makespan, total_turns, total_waits`。
- `ablation_*.csv`：2—3 组权重/开关的消融结果。

中间文件请放到 `results/tmp/`（已被 `.gitignore` 忽略）。只提交最终交付物，不要提交临时日志或缓存。
