from __future__ import annotations

import json
from pathlib import Path
from interfaces import GridMap

SCENES_DIR = Path(__file__).resolve().parent / "data" / "scenes"


def _validate(grid: GridMap) -> None:
    if grid.width <= 0 or grid.height <= 0:
        raise ValueError(f"invalid dimensions in scene {grid.scene_type}")
    cells = {(x, y) for x in range(grid.width) for y in range(grid.height)}
    if not grid.obstacles <= cells:
        raise ValueError(f"obstacle outside map in scene {grid.scene_type}")
    if set(grid.starts) != set(grid.goals):
        raise ValueError(f"starts/goals robot IDs differ in scene {grid.scene_type}")
    for rid, pos in {**grid.starts, **grid.goals}.items():
        if pos not in cells or pos in grid.obstacles:
            raise ValueError(f"robot {rid} has invalid endpoint in scene {grid.scene_type}")
    if len(set(grid.starts.values())) != len(grid.starts) or len(set(grid.goals.values())) != len(grid.goals):
        raise ValueError(f"duplicate endpoints in scene {grid.scene_type}")
    if set(grid.starts.values()) & set(grid.goals.values()):
        raise ValueError(f"start overlaps goal in scene {grid.scene_type}")


def load_scene(name_or_path: str) -> GridMap:
    candidate = Path(name_or_path)
    if candidate.suffix.lower() != ".json":
        candidate = SCENES_DIR / f"{name_or_path}.json"
    if not candidate.is_absolute():
        candidate = Path(__file__).resolve().parent / candidate
    try:
        data = json.loads(candidate.read_text(encoding="utf-8-sig"))
    except FileNotFoundError as exc:
        raise FileNotFoundError(f"scene not found: {name_or_path}") from exc
    grid = GridMap(width=int(data["width"]), height=int(data["height"]),
                   obstacles={tuple(p) for p in data.get("obstacles", [])},
                   starts={int(k): tuple(v) for k, v in data["starts"].items()},
                   goals={int(k): tuple(v) for k, v in data["goals"].items()},
                   scene_type=str(data["scene_type"]))
    _validate(grid)
    return grid


def list_scenes() -> list[str]:
    return sorted(p.stem for p in SCENES_DIR.glob("*.json"))


def save_scene(grid: GridMap, path: str | Path) -> None:
    _validate(grid)
    payload = {"scene_type": grid.scene_type, "width": grid.width, "height": grid.height,
               "obstacles": [list(p) for p in sorted(grid.obstacles)],
               "starts": {str(k): list(v) for k, v in sorted(grid.starts.items())},
               "goals": {str(k): list(v) for k, v in sorted(grid.goals.items())}}
    out = Path(path); out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(); parser.add_argument("--scene", default="crossroad")
    g = load_scene(parser.parse_args().scene)
    print(g)


