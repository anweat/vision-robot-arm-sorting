"""Parameters for src/planning: config/motion_planning.json, plus read-only facts from other configs."""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "spatial"))

from params import compute  # noqa: E402  which sheet and tuning file this run uses (doc 55 参2)

CONFIG_DIR = ROOT / "config"
P = json.loads((CONFIG_DIR / "motion_planning.json").read_text(encoding="utf-8"))
ARM = json.loads((CONFIG_DIR / "arm_limits.json").read_text(encoding="utf-8"))

TABLE_Z = float(P["table_z_model_m"])
BLOCK = compute.block_side_m()      # doc 55 参4: one definition, motion_planning.json block_side_m
G = P["grasp"]
R = P["release"]
ROLL_ZERO = float(P["roll"]["zero_deg"])
ROLL_SIGN = float(P["roll"]["sign"])
LIMITS = {int(k): tuple(v) for k, v in P["joint_limits_deg"].items() if k.isdigit()}
J5_VERIFIED = compute.j5_verified()   # the site file's value, else motion_planning.json (doc 55 参3)
PATH = P["path"]
BINS_NAME = compute.bins_design()   # doc 55 参4: one definition, motion_planning.json bins


def map_name() -> str:
    """The printed sheet this run works on: the site file or this run's choice over `motion_planning.json`."""
    return compute.map_name()


def map_placement(name: str | None = None) -> tuple[float, float]:
    """(dx, dy): base = map + (dx, dy), from the map's placement."""
    d = json.loads((CONFIG_DIR / f"{Path(name).stem if name else map_name()}.json").read_text(
        encoding="utf-8"))["placement"]["base_from_map"]
    return float(d["dx"]), float(d["dy"])
