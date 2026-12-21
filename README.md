# 仓储多机器人协同避碰系统

## 分支规则
- main：里程碑，仅组长合并
- dev：每周五集成
- feat/A-map / feat/B-planner / feat/C-eval / feat/D-viz

## 文件归属
- A: map_loader.py, independent_astar.py, path_io.py
- B: reservation_table.py, space_time_astar.py, cost_model.py, conflict_resolver.py
- C: conflict_detector.py, batch_runner.py, metrics.py
- D: animate.py, pygame_demo.py
- interfaces.py / run_pipeline.py / README.md：组长维护

## 运行
python run_pipeline.py
