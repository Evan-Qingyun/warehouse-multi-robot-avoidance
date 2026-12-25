"""C：批量评测入口：同一批场景上运行多种规划器，并写出 EvalRow 主表。

用法（在仓库根目录执行）：
    python batch_runner.py --out results/main_table.csv
    python batch_runner.py --out results/ablation_weights.csv --config ablation_configs/ablation.json

真实评测通过 A/B 的公共接口导入：
- map_loader.load_scene
- independent_astar.plan_independent
- cost_model.CostWeights + cooperative_planner.plan_cooperative

统计/CSV 结构参考 openplan-labs/pymapf（MIT）的 benchmark.py
（RunResult / BenchmarkReport.success_rate / to_csv）；本文件为项目定制实现。
"""

from __future__ import annotations

import argparse
import csv
import importlib
import json
import math
import sys
from dataclasses import asdict, dataclass, fields
from pathlib import Path
from typing import Any, Mapping, Sequence

from conflict_detector import count_conflict_types, detect_conflicts
from interfaces import EvalRow, GridMap, PlanResult
from metrics import compute_eval_row, validate_plan

DEFAULT_SCENES = ("crossroad", "narrow", "warehouse")
WEIGHT_KEYS = ("w_time", "w_turn", "w_wait", "w_startstop")

PURE_TIME_WEIGHTS = {"w_time": 1.0, "w_turn": 0.0, "w_wait": 0.0, "w_startstop": 0.0}
DUAL_W1_WEIGHTS = {"w_time": 1.0, "w_turn": 0.3, "w_wait": 0.2, "w_startstop": 0.1}
DUAL_W2_WEIGHTS = {"w_time": 1.0, "w_turn": 0.8, "w_wait": 0.5, "w_startstop": 0.3}

CSV_FIELDS = [item.name for item in fields(EvalRow)]


@dataclass(frozen=True)
class PlannerConfig:
    """一个待评测规划器的配置。"""

    name: str
    kind: str  # "independent" 或 "cooperative"
    weights: Mapping[str, float] | None = None
    use_resolver: bool = False


@dataclass
class BatchResult:
    """一次批量评测的结果与诊断信息。"""

    rows: list[EvalRow]
    failures: list[dict[str, str]]
    warnings: list[dict[str, Any]]
    conflict_breakdown: dict[str, dict[str, dict[str, int]]]
    report_path: str


def _normalise_weights(raw: Any, planner_name: str) -> dict[str, float]:
    if not isinstance(raw, Mapping):
        raise ValueError(f"{planner_name}: weights must be an object")
    missing = set(WEIGHT_KEYS) - set(raw)
    extra = set(raw) - set(WEIGHT_KEYS)
    if missing or extra:
        raise ValueError(
            f"{planner_name}: weights keys must be {list(WEIGHT_KEYS)}; "
            f"missing={sorted(missing)}, extra={sorted(extra)}"
        )
    weights: dict[str, float] = {}
    for key in WEIGHT_KEYS:
        try:
            value = float(raw[key])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{planner_name}: weight {key} is not a number") from exc
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{planner_name}: weight {key} must be finite and >= 0")
        weights[key] = value
    return weights


def load_planner_configs(path: str | Path) -> tuple[PlannerConfig, ...]:
    """读取 ablation_configs/*.json 中的规划器配置列表。"""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    items = data.get("planners") if isinstance(data, dict) else data
    if not isinstance(items, list) or not items:
        raise ValueError("config must contain a non-empty 'planners' list")

    configs: list[PlannerConfig] = []
    seen_names: set[str] = set()
    for item in items:
        if not isinstance(item, Mapping):
            raise ValueError("each planner config must be an object")
        name = item.get("name")
        kind = item.get("kind")
        if not isinstance(name, str) or not name:
            raise ValueError("planner config needs a non-empty string 'name'")
        if name in seen_names:
            raise ValueError(f"duplicate planner name: {name}")
        seen_names.add(name)

        if kind == "independent":
            configs.append(PlannerConfig(name=name, kind=kind))
        elif kind == "cooperative":
            weights = _normalise_weights(item.get("weights"), name)
            configs.append(
                PlannerConfig(
                    name=name,
                    kind=kind,
                    weights=weights,
                    use_resolver=bool(item.get("use_resolver", False)),
                )
            )
        else:
            raise ValueError(f"{name}: unknown planner kind {kind!r}")
    return tuple(configs)


def default_main_planners() -> tuple[PlannerConfig, ...]:
    """主表固定的三种规划器配置（对应操作手册 3.6 / 3.8）。"""
    return (
        PlannerConfig(name="independent_astar", kind="independent"),
        PlannerConfig(
            name="cooperative_time",
            kind="cooperative",
            weights=dict(PURE_TIME_WEIGHTS),
            use_resolver=False,
        ),
        PlannerConfig(
            name="cooperative_dual_w1",
            kind="cooperative",
            weights=dict(DUAL_W1_WEIGHTS),
            use_resolver=True,
        ),
    )


def _import_dependency(module_name: str) -> Any:
    try:
        return importlib.import_module(module_name)
    except ModuleNotFoundError as exc:
        if exc.name == module_name:
            raise RuntimeError(
                f"缺少 {module_name}.py：请先合入 A/B 的模块后再运行真实批量评测。"
                " 当前可先执行 C 的单元测试验证评测逻辑。"
            ) from exc
        raise


class RepoBackend:
    """调用仓库中 A/B 真实模块的适配层（不复制、不修改它们的算法）。"""

    def __init__(self) -> None:
        self.map_loader = _import_dependency("map_loader")
        self.independent_astar = _import_dependency("independent_astar")
        self.cost_model = _import_dependency("cost_model")
        self.cooperative_planner = _import_dependency("cooperative_planner")

    def load_scene(self, scene: str) -> GridMap:
        return self.map_loader.load_scene(scene)

    def plan_independent(self, grid: GridMap) -> PlanResult:
        return self.independent_astar.plan_independent(grid)

    def plan_cooperative(
        self,
        grid: GridMap,
        weights: Mapping[str, float] | None,
        use_resolver: bool,
    ) -> PlanResult:
        cost_weights = self.cost_model.CostWeights(**dict(weights or {}))
        return self.cooperative_planner.plan_cooperative(
            grid, weights=cost_weights, use_resolver=use_resolver
        )


def write_eval_csv(rows: Sequence[EvalRow], out_path: str | Path) -> Path:
    """把 EvalRow 列表按固定表头写入 UTF-8 CSV。"""
    path = Path(out_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow(asdict(row))
    return path


def _default_report_path(out_path: Path) -> Path:
    return out_path.parent / "tmp" / f"{out_path.stem}_report.json"


def run_batch(
    scenes: Sequence[str],
    planner_configs: Sequence[PlannerConfig],
    backend: Any,
    out_path: str | Path,
    report_path: str | Path | None = None,
) -> BatchResult:
    """在相同场景/起终点上运行全部配置，返回行数据和诊断信息。"""
    out_path = Path(out_path)
    report_path = (
        Path(report_path) if report_path is not None else _default_report_path(out_path)
    )

    rows: list[EvalRow] = []
    failures: list[dict[str, str]] = []
    warnings: list[dict[str, Any]] = []
    breakdown: dict[str, dict[str, dict[str, int]]] = {}

    for scene in scenes:
        breakdown[scene] = {}
        try:
            grid = backend.load_scene(scene)
        except Exception as exc:  # 记录失败，不静默吞掉
            message = f"{type(exc).__name__}: {exc}"
            for config in planner_configs:
                failures.append(
                    {"scene": scene, "planner": config.name, "stage": "load_scene",
                     "error": message}
                )
            print(f"[batch] FAIL load_scene {scene}: {message}", file=sys.stderr)
            continue

        for config in planner_configs:
            try:
                if config.kind == "independent":
                    plan = backend.plan_independent(grid)
                elif config.kind == "cooperative":
                    plan = backend.plan_cooperative(
                        grid,
                        weights=config.weights,
                        use_resolver=config.use_resolver,
                    )
                else:
                    raise ValueError(f"unknown planner kind: {config.kind!r}")

                events = detect_conflicts(plan.paths)
                issues = validate_plan(grid, plan)
                row = compute_eval_row(
                    scene, config.name, grid, plan, conflicts=events
                )
            except Exception as exc:
                message = f"{type(exc).__name__}: {exc}"
                failures.append(
                    {"scene": scene, "planner": config.name, "stage": "evaluate",
                     "error": message}
                )
                print(
                    f"[batch] FAIL {scene}/{config.name}: {message}",
                    file=sys.stderr,
                )
                continue

            rows.append(row)
            breakdown[scene][config.name] = count_conflict_types(events)
            if issues:
                warnings.append(
                    {"scene": scene, "planner": config.name, "issues": issues}
                )

    write_eval_csv(rows, out_path)

    report = {
        "scenes": list(scenes),
        "planners": [
            {
                "name": config.name,
                "kind": config.kind,
                "weights": dict(config.weights) if config.weights is not None else None,
                "use_resolver": config.use_resolver,
            }
            for config in planner_configs
        ],
        "row_count": len(rows),
        "failures": failures,
        "warnings": warnings,
        "conflict_breakdown": breakdown,
    }
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )

    return BatchResult(
        rows=rows,
        failures=failures,
        warnings=warnings,
        conflict_breakdown=breakdown,
        report_path=str(report_path),
    )


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="C：批量评测独立 A*/协同 A*/双目标协同 A* 并输出 EvalRow CSV"
    )
    parser.add_argument("--out", default="results/main_table.csv",
                        help="输出 CSV 路径（默认 results/main_table.csv）")
    parser.add_argument("--config", default=None,
                        help="规划器配置 JSON；不传则使用主表固定三种规划器")
    parser.add_argument("--scenes", default=None,
                        help="逗号分隔的场景名；默认 crossroad,narrow,warehouse")
    parser.add_argument("--report", default=None,
                        help="失败/警告/冲突归因报告 JSON（默认 results/tmp/<主文件名>_report.json）")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _build_parser().parse_args(argv)

    if args.config is not None:
        try:
            planners = load_planner_configs(args.config)
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            print(f"[batch] 配置错误: {exc}", file=sys.stderr)
            return 2
    else:
        planners = default_main_planners()

    if args.scenes is None:
        scenes = list(DEFAULT_SCENES)
    else:
        scenes = [item.strip() for item in args.scenes.split(",") if item.strip()]
        if not scenes:
            print("[batch] --scenes 不能为空", file=sys.stderr)
            return 2

    try:
        backend = RepoBackend()
    except RuntimeError as exc:
        print(f"[batch] 无法开始真实评测: {exc}", file=sys.stderr)
        return 2

    try:
        result = run_batch(scenes, planners, backend, args.out, args.report)
    except Exception as exc:
        print(f"[batch] 批量评测异常终止: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2

    print(f"已写出 {len(result.rows)} 行 -> {args.out}")
    print(f"诊断报告 -> {result.report_path}")
    if result.failures:
        print(f"有 {len(result.failures)} 个规划器/场景运行失败，详见报告。", file=sys.stderr)
    if result.warnings:
        print(f"有 {len(result.warnings)} 行 PlanResult 统计/合法性校核警告，详见报告。", file=sys.stderr)
    return 0 if not result.failures and not result.warnings else 1


if __name__ == "__main__":
    raise SystemExit(main())
