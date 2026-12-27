from __future__ import annotations

import json
from interfaces import PlanResult

def save_plan(plan: PlanResult, path: str) -> None:
    data = {"paths": {str(k): [list(p) for p in v] for k,v in plan.paths.items()}, "makespan": plan.makespan, "wait_steps": {str(k):v for k,v in plan.wait_steps.items()}, "turn_count": {str(k):v for k,v in plan.turn_count.items()}, "decision_log": plan.decision_log}
    with open(path, "w", encoding="utf-8") as f: json.dump(data, f, ensure_ascii=False, indent=2)

def load_plan(path: str) -> PlanResult:
    with open(path, encoding="utf-8") as f: d=json.load(f)
    return PlanResult(paths={int(k): [tuple(p) for p in v] for k,v in d["paths"].items()}, makespan=int(d["makespan"]), wait_steps={int(k):int(v) for k,v in d.get("wait_steps",{}).items()}, turn_count={int(k):int(v) for k,v in d.get("turn_count",{}).items()}, decision_log=d.get("decision_log", []))

