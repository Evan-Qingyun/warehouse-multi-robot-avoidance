# 成员 A 工作手册：地图与独立 A* 基线

> **文件用途**：A 的上手与工作手册，说明工作内容、实现步骤、验收清单和答辩要点。
>
> **功能分支**：`feat/A-map`
>
> **角色定位**：数据与基线的负责人，为 B、C、D 提供统一的地图和“各自最短路”的独立 A* 基线。
>
> **负责文件**：`map_loader.py`、`independent_astar.py`、`path_io.py`、`data/scenes/`（测试可放 `tests/test_A_*.py`）

开始前请先读 [总览与统一约定](README.md) 和仓库根目录 [README.md](../README.md)。本手册中的时间、坐标、路径口径均以总览第 3 节为准。

## 1. 你要做什么

一句话目标：**实现一个可重复加载的三类仓库场景库和独立 A* 规划器，为后续协同规划和冲突检测提供公平的对比基线。**

### 1.1 工作内容总表

| 任务 | 具体要做什么 | 产出 | 完成标准 |
|---|---|---|---|
| 必做 1：地图与场景加载 | 实现按名称或路径读取场景、保存场景、校验地图合法性 | `map_loader.py`、`data/scenes/` | 三类场景都能加载成合法的 `GridMap` |
| 必做 2：三类固定场景 | 设计并保存十字路口、窄通道避让位、货架区各一张固定地图及起终点 | `crossroad.json`、`narrow.json`、`warehouse.json` | 地图可复现；起终点合法；独立 A* 运行后能暴露出冲突 |
| 必做 3：独立 A* 基线 | 对每台机器人只考虑静态障碍，单独规划最短路径，不考虑其他机器人 | `independent_astar.py` | 每辆车都能到达自己的终点；路径合法且最短 |
| 必做 4：路径读写 | 把 `PlanResult` 保存为 JSON 并读回，供 C/D 使用 | `path_io.py` | 保存再读取后内容与原对象一致 |
| 完善与交付 | 固定同一批起终点供 B/C/D 复用；补多机器人规模与测试；核对基线公平性；写算法说明并参与答辩 | 场景测试、场景说明、答辩材料 | 同一组 `GridMap` 被 B/C/D 复用且结果一致；报告能解释地图设计与独立 A* 为何产生冲突 |
| 可选增强 | 补 1—2 张 MovingAI 公开地图 | 可选地图与说明 | 不影响上述主线交付 |

### 1.2 你不负责的内容

- 不实现预约表、Space-Time A*、协同规划（B 负责）。
- 不实现冲突检测和批量评测（C 负责）。
- 不实现动画、不修改 `run_pipeline.py`（D 负责）。
- 不修改 `interfaces.py`、根 README、`.gitignore`（由组长统一改）。
- 主线完全不用 GPU。

## 2. 需要掌握的知识与数据格式

### 2.1 `GridMap` 接口

来自 `interfaces.py`：

```python
@dataclass
class GridMap:
    width: int
    height: int
    obstacles: set[tuple[int, int]]
    starts: dict[int, tuple[int, int]]
    goals: dict[int, tuple[int, int]]
    scene_type: str  # "crossroad" / "narrow" / "warehouse"
```

### 2.2 统一的 JSON 场景格式（已确定）

`data/scenes/` 下每个场景一个 JSON 文件。JSON 的键只能是字符串，所以 `map_loader.py` 加载时要把机器人编号转成 `int`，把坐标列表转成 `tuple`，把障碍列表转成 `set`。

字段名和类型固定如下；地图尺寸和起终点由 A 按场景要求设计。示例 `data/scenes/crossroad.json`：

```json
{
  "scene_type": "crossroad",
  "width": 7,
  "height": 7,
  "obstacles": [],
  "starts": {"0": [0, 3], "1": [3, 0]},
  "goals": {"0": [6, 3], "1": [3, 6]}
}
```

这个示例中，机器人 0 沿第 3 行从左到右，机器人 1 沿第 3 列从上到下，二者最短路径都会在 `(3, 3)`、`t = 3` 相遇，最适合验证“独立 A* 会产生顶点冲突，协同规划应该避碰”。

### 2.3 三类场景的设计要求

每个场景固定 **1 张地图**、使用 2—4 台机器人，保证可复现；地图尺寸保持小型（推荐 5×5 到 12×12）。

| `scene_type` | 地图特征 | 希望暴露的基线问题 | 建议机器人 |
|---|---|---|---|
| `crossroad` | 十字交叉通道或开阔路口 | 两车同时到同一路口（顶点冲突） | 2 台对向/垂直来车 |
| `narrow` | 单格宽窄通道，旁边有避让位（侧袋） | 两车迎面相遇，需要一车等待或进避让位；最容易出现边冲突 | 2 台相向而行 |
| `warehouse` | 货架排列成行，通道交叉，多起点多终点 | 多车路径交叉、等待/绕路，演示多机器人规模 | 3—4 台 |

设计要求：

- 起点、终点在地图内且不在障碍上；不同机器人的起点不重复、终点不重复；起点与任何机器人终点不要重合（避免一开始就“到达”）。
- 每台机器人在只考虑静态障碍时都至少有一条到终点的路。
- 地图文件保持小、固定，不要把随机种子每次改变；后续如果做多组随机地图，另存并在报告中说明。
- 三类场景的文件名固定为 `crossroad.json`、`narrow.json`、`warehouse.json`。
- 起点/终点配置固定后不要随意改，否则 B/C/D 的实验结果无法比较。

### 2.4 关于 MovingAI 公开地图（可选，不阻塞主线）

优先支持自己的简单 JSON 即可。有余力时再在 `map_loader.py` 中增加 `.map`/`.scen` 的读取：`.map` 的 `@`/`O` 等表示障碍、`.`/`G` 表示可通行，`.scen` 给出起点终点。先保证三类固定场景稳定；公开地图是可选增强，不影响主线交付。

## 3. 分步骤实现教程

### 第 1 步：进入自己的分支并同步 dev

在 Git Bash 中（仓库路径按自己电脑调整）：

```bash
cd ~/Desktop/人工智能导论/warehouse-multi-robot
git switch dev
git pull --ff-only
git switch -c feat/A-map
git push -u origin feat/A-map
```

如果分支已经存在，用 `git switch feat/A-map` 代替 `git switch -c`。其他组员和你的推送遇到网络问题，按 [总览第 6 节](README.md#6-遇到网络问题) 改用 SSH over 443。

先看一眼现有的 `interfaces.py`、`README.md`，确认自己没有落后于 `dev`。

### 第 2 步：写 `map_loader.py`

公共函数接口（已确定，见总览 3.5）：

```python
from pathlib import Path
from interfaces import GridMap

SCENES_DIR = Path(__file__).resolve().parent / "data" / "scenes"

def load_scene(name_or_path: str) -> GridMap:
    """按场景名（crossroad/narrow/warehouse）或 JSON 路径加载为 GridMap。"""

def list_scenes() -> list[str]:
    """返回可用场景名（不含 .json）。"""

def save_scene(grid: GridMap, path: str | Path) -> None:
    """可选：把 GridMap 写回 JSON，方便调试。"""
```

实现要点：

1. 用 `Path(__file__).resolve().parent` 定位项目根，**不要依赖当前工作目录**；这样从子目录运行也能找到地图。
2. 用 `encoding="utf-8"` 读取 JSON。
3. 转换类型：`obstacles=set(map(tuple, data["obstacles"]))`；`starts={int(k): tuple(v) ...}`；`goals` 同理。
4. 加载后做基本校验：宽高为正、起终点/障碍在界内、起终点互不为障碍、各机器人起点终点不重复。校验失败抛出带场景名的 `ValueError`。
5. 使用 `argparse` 或 `__main__` 写一个简单命令行可选：`python map_loader.py --scene crossroad`，打印宽高、障碍数、起终点。

### 第 3 步：手工创建三类场景文件

在 `data/scenes/` 下创建 `crossroad.json`、`narrow.json`、`warehouse.json`。建议边画边检查。例如可以在草稿中把地图画成字符图（`.=`自由、`#`=障碍、`0/1/...`=起点、`a/b/...`=终点），确认没有孤立区域再转成 JSON。

每建一张就加载并打印：

```bash
python -c "from map_loader import load_scene; g=load_scene('crossroad'); print(g)"
```

### 第 4 步：实现 `independent_astar.py`

公共接口（已确定，见总览 3.5）：

```python
from interfaces import GridMap, PlanResult

def plan_independent(grid: GridMap) -> PlanResult:
    ...
```

算法要求：

- 对每个机器人 **单独**运行 A*，只考虑静态障碍和边界，**完全不考虑其他机器人**，这样独立基线才会产生冲突。
- 四邻域、单位步长代价；`g(n)` 步数，启发式 `h(n)` = 到该机器人终点的曼哈顿距离。
- 使用 `heapq` 做开放列表；建议入堆键为 `(f, g, x, y)` 或加一个递增序号，保证同分时结果可复现。
- 记录 `parent` 并回溯路径；路径格式 `[(x0,y0), ..., (xT,yT)]`。
- 如果某机器人不可达，抛出明确异常（例如 `ValueError(f"robot {rid} cannot reach goal in scene {grid.scene_type}")`），不要静默返回空路径。
- 对每台机器人的路径计算 `turn_count`，`wait_steps` 填 0；`makespan = max(len(path) - 1 for path in paths.values())`；`decision_log=[]`。
- 所有计算结果只依赖于 `grid`，不使用随机数。

伪代码回顾：

```text
open = [(h(start), 0, start)]
g[start] = 0; parent = {}
while open 非空:
    弹出 f 最小的节点 u
    if u == goal: 回溯 parent 得到路径，结束
    for v in 四邻域(u):
        if v 越界或是障碍: continue
        tentative = g[u] + 1
        if tentative < g.get(v, ∞):
            parent[v] = u; g[v] = tentative
            将 v 入堆，优先级 f = tentative + manhattan(v, goal)
若无路径: 抛出异常
```

### 第 5 步：实现 `path_io.py`

公共接口（已确定，见总览 3.5）：

```python
from interfaces import PlanResult

def save_plan(plan: PlanResult, path: str) -> None: ...
def load_plan(path: str) -> PlanResult: ...
```

JSON 序列化时注意：

- `paths`、`wait_steps`、`turn_count` 的 `int` 键、坐标 `tuple` 在 JSON 中会变成字符串/列表，读回时必须转回 `int` 和 `tuple`。
- 保留 `makespan`、`decision_log`。可以约定文件包含 `{"paths": {"0": [[0,0], ...]}, ...}`。
- 这个模块供 C/D 读真实路径用，所以写完后自己 `save_plan` → `load_plan`，确认 `loaded == plan`。

### 第 6 步：写自测并验证

建议在 `tests/test_A_map.py` 用 Python 自带的 `unittest`（不额外装库）：

```python
from map_loader import load_scene, list_scenes
from independent_astar import plan_independent

def check_path(grid, path):
    assert path[0] == grid.starts[rid]
    assert path[-1] == grid.goals[rid]
    assert len(path) >= 2
    for x, y in path:
        assert 0 <= x < grid.width and 0 <= y < grid.height
        assert (x, y) not in grid.obstacles
    for a, b in zip(path, path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1  # 独立 A* 不应该等待
```

（上面片段里的 `rid` 需要按 `for rid, path in plan.paths.items()` 补全。）

必须检查：

- `list_scenes()` 至少包含三类场景；每个都能 `load_scene`。
- 每张地图中每个机器人都有路径；起终点、边界、障碍合法。
- 独立 A* 路径没有等待步、长度等于最短步数（可另用 BFS 验证最短性）；`makespan == max(len(p)-1)`。
- 在 `crossroad` 中，对独立 A* 的路径运行 C 的冲突检测器（C 未完成前可先用肉眼或简单脚本），应该能报出至少一个顶点冲突；`narrow` 中应能构造出边冲突或顶点冲突。
- `path_io` 往返一致。

运行：

```bash
python -m unittest discover -s tests -p "test_A_*.py" -v
python run_pipeline.py          # 确认没有破坏原有 mock 输出
```

### 第 7 步：提交、推送、提 PR

```bash
git status
git add map_loader.py independent_astar.py path_io.py data/scenes tests/test_A_map.py
git commit -m "feat(A): 完成三类场景与独立A*基线"
git fetch origin
git merge origin/dev
git push
```

到 GitHub → Pull requests → New pull request：**base 选 `dev`，compare 选 `feat/A-map`**。标题和正文可参考：

```text
标题：[A] 三类场景、独立 A* 与路径读写

完成内容：
- map_loader.py 支持按名称/路径加载并校验三类 JSON 场景
- data/scenes/ 增加 crossroad / narrow / warehouse 三张固定地图
- independent_astar.py 完成逐机器人独立 A*
- path_io.py 完成 PlanResult 的 JSON 往返

验证：
- python -m unittest discover -s tests -p "test_A_*.py" -v 通过
- python run_pipeline.py 仍输出 pipeline mock OK

需要协同：
- 请 C 用 conflict_detector 对 crossroad 的独立 A* 路径验证能报出冲突
```

## 4. 验收清单

- [ ] `python -c "from map_loader import list_scenes; print(list_scenes())"` 能看到三类场景。
- [ ] 三类场景都能加载成 `GridMap`，坐标、类型、场景名正确。
- [ ] 每台机器人独立 A* 均能到达自己的终点，路径合法且最短。
- [ ] 路径数据符合 `interfaces.PlanResult`，等待/转弯统计口径按总览第 3 节。
- [ ] `crossroad` 的独立 A* 路径能被 C 检出冲突（这是故意保留的基线缺点，不是 bug）。
- [ ] `save_plan` 后 `load_plan` 与原对象一致。
- [ ] 没有修改 `interfaces.py`、`run_pipeline.py` 或别人的模块。
- [ ] 已提交并 push 到 `feat/A-map`，PR 已发起。

## 5. 与其他成员的接口

- **给 B**：B 调用 `load_scene(...)` 拿到 `GridMap`；`GridMap` 的 `starts/goals` 是统一的起终点批次，B 不要修改它们。
- **给 C**：C 对 `plan_independent(grid).paths` 做冲突检测；C 的批量评测主表会引用你固定的场景名和起终点。
- **给 D**：D 用 `GridMap` 的 `width/height/obstacles/starts/goals` 画地图和机器人；用 `PlanResult.paths` 画移动。
- 如果发现接口缺少字段或要改场景，先在群里说，不要直接改 `interfaces.py`。公共文件由组长维护。

## 6. 常见坑

1. **把独立 A* 写成考虑其他机器人**：那就不再是基线。独立 A* 必须“各自最短路、允许冲突”。
2. **坐标/时间下标混淆**：`path[t]` 是时刻 `t` 的位置，不是第 `t` 步后的位置；到达时刻是 `len(path)-1`。
3. **起终点和障碍重合**：加载校验要拦住；仓库地图要检查每台机器人都可通行。
4. **JSON 键变字符串**：`starts["0"]` 与 `starts[0]` 不相等，加载时务必转换。
5. **每次运行结果不同**：同分时堆的 tie-break 要确定，不要用无种子的随机。
6. **路径过长/不是最短**：检查四邻域集合、启发式和 `g` 值更新；用 BFS 交叉验证几步长度的简单地图。
7. **改动范围越界**：只改自己名下的文件；要动公共文件找组长。

## 7. 答辩/报告要点

- 为什么选用 A* 和曼哈顿启发式；独立 A* 的状态只含静态地图，为什么快但不是多机器人可行方案。
- 三类场景分别想暴露什么冲突；地图尺寸、机器人数、起终点如何固定保证公平对比。
- 独立 A* 的冲突是基线的“特征”，后续 B 的协同规划和 C 的指标要与此对比。
- 说明你负责的数据与基线哪些是原创代码、哪些只是参考了经典 A* 算法。
