"""Parameters for src/planning: config/motion_planning.json, plus read-only facts from other configs."""

from __future__ import annotations

import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "spatial"))

# A site overlay (docs/current/52 Z2.1): the field values live in another config directory and the repo keeps
# its defaults. Set ARM_CONFIG_DIR to that directory; the board and the host must both point at the same one.
CONFIG_DIR = Path(os.environ["ARM_CONFIG_DIR"]) if os.environ.get("ARM_CONFIG_DIR") else ROOT / "config"
P = json.loads((CONFIG_DIR / "motion_planning.json").read_text(encoding="utf-8"))
ARM = json.loads((CONFIG_DIR / "arm_limits.json").read_text(encoding="utf-8"))

TABLE_Z = float(P["table_z_model_m"])
BLOCK = float(P["block_side_m"])
G = P["grasp"]
R = P["release"]
ROLL_ZERO = float(P["roll"]["zero_deg"])
ROLL_SIGN = float(P["roll"]["sign"])
LIMITS = {int(k): tuple(v) for k, v in P["joint_limits_deg"].items() if k.isdigit()}
J5_VERIFIED = tuple(P["joint_limits_deg"].get("j5_verified_deg", LIMITS[5]))
PATH = P["path"]
MAP_NAME = os.environ.get("ARM_MAP", P["map"])
BINS_NAME = P["bins"]


def map_placement(name: str = MAP_NAME) -> tuple[float, float]:
    """(dx, dy): base = map + (dx, dy), from the map's placement."""
    d = json.loads((CONFIG_DIR / f"{name}.json").read_text(encoding="utf-8"))["placement"]["base_from_map"]
    return float(d["dx"]), float(d["dy"])
