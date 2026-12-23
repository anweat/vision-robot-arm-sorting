"""The computing settings that used to come from the environment (doc 55 参2).

    from params import compute
    compute.use(map="map_a4_v2")            # a command line or a flow script names this run's sheet
    compute.map_name()  compute.tuning_path()  compute.debug("collision")

Defaults are the config files themselves: `motion_planning.json` names the sheet, `planning_tuning.json` is the
tuning file. `config/site/lab.json` (doc 55 参3) overrides them once it exists, and this run's own choice wins over
both. Nothing under `planning/`, `perception/`, `spatial/` reads `os.environ` any more; the entries that still
accept `ARM_MAP` read it and call `use()` (doc 55 参2).
"""
from __future__ import annotations

import json
from pathlib import Path

from . import Params

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config"
SITE = CONFIG / "site" / "lab.json"


def _defaults() -> dict:
    planned = json.loads((CONFIG / "motion_planning.json").read_text(encoding="utf-8"))
    gripper = json.loads((CONFIG / "arm_limits.json").read_text(encoding="utf-8"))["gripper"]
    limits = planned["joint_limits_deg"]
    j5 = limits.get("j5_verified_deg", limits["5"])
    return dict(compute=dict(map=planned["map"], tuning="planning_tuning.json",
                             debug=dict(collision=False, grasp=False)),
                machine=dict(j5_verified_deg=[float(j5[0]), float(j5[1])],
                             block_side_m=float(planned["block_side_m"]),
                             bins=str(planned["bins"]),
                             grip_command_deg=float(gripper["grip_command_deg"]),
                             open_deg=float(gripper["open_deg"]),
                             open_wide_deg=float(gripper["open_wide_deg"])),
                perception=_section("perception.json"),
                execution=_section("execution.json"))


def _section(name: str) -> dict:
    """config/<name> without the `_note` line (doc 55 参5)."""
    return {k: v for k, v in json.loads((CONFIG / name).read_text(encoding="utf-8")).items()
            if not k.startswith("_")}


def load(overrides: dict | None = None) -> Params:
    """The three layers of 参1, over this module's defaults."""
    return Params(defaults=_defaults(), site=SITE if SITE.exists() else None, overrides=overrides or None)


_CURRENT: Params | None = None


def current() -> Params:
    global _CURRENT
    if _CURRENT is None:
        _CURRENT = load()
    return _CURRENT


def use(map: str | None = None, tuning: str | Path | None = None, collision_debug: bool | None = None,
        grasp_debug: bool | None = None, values: dict | None = None) -> Params:
    """What this run asks for; what is not given keeps the config's (or the site file's) value.

    `values` takes flat keys as `compute.all()` lists them, e.g. `{"perception.blocks.det_min_conf": 0.9}`
    (doc 55 参5): one threshold for one run without editing a file.
    """
    overrides = {}
    if map is not None:
        overrides["compute.map"] = Path(str(map)).stem
    if tuning is not None:
        overrides["compute.tuning"] = str(tuning)
    if collision_debug is not None:
        overrides["compute.debug.collision"] = bool(collision_debug)
    if grasp_debug is not None:
        overrides["compute.debug.grasp"] = bool(grasp_debug)
    overrides.update(values or {})
    global _CURRENT
    _CURRENT = load(overrides)
    return _CURRENT


def map_name() -> str:
    return str(current()["compute.map"])


def perception(section: str) -> dict:
    """config/perception.json <section>, with the site file's overrides applied (doc 55 参5)."""
    return _leaves(f"perception.{section}")


def execution(section: str) -> dict:
    """config/execution.json <section>, with the site file's overrides applied (doc 55 参5)."""
    return _leaves(f"execution.{section}")


def _leaves(prefix: str) -> dict:
    """The flat keys under `prefix`: what a module reads as its own constants."""
    values = current()
    head = prefix + "."
    return {key[len(head):]: values.get(key) for key in values.keys() if key.startswith(head)}


def map_path(name: str | None = None) -> Path:
    return CONFIG / f"{Path(name).stem if name else map_name()}.json"


def tuning_path() -> Path:
    p = Path(str(current()["compute.tuning"]))
    return p if p.is_absolute() else CONFIG / p.name


def debug(which: str) -> bool:
    """A debug print switched on for this run (`collision`, `grasp`)."""
    return bool(current()[f"compute.debug.{which}"])


def j5_verified() -> tuple[float, float]:
    """The J5 range this arm has been checked in (doc 55 参3): the site file's value, else motion_planning.json.

    Both places that used to carry their own number read this one: `hardware/motion.py` refuses commands
    outside it, `planning/config.py` flags plans that need it.
    """
    lo, hi = current()["machine.j5_verified_deg"]
    return float(lo), float(hi)


def block_side_m() -> float:
    """The cube edge in metres (doc 55 参4): motion_planning.json `block_side_m` is the one definition."""
    return float(current()["machine.block_side_m"])


def bins_design() -> str:
    """The bin design a scene is built from unless the caller names another (doc 55 参4)."""
    return str(current()["machine.bins"])


def gripper_deg() -> dict:
    """The three J6 commands the flow sends (doc 55 参4): arm_limits.json `gripper`, one definition."""
    return dict(grip=_num(current()["machine.grip_command_deg"]),
                open=_num(current()["machine.open_deg"]),
                wide=_num(current()["machine.open_wide_deg"]))


def _num(value):
    """133.0 -> 133, so logs and comparisons keep the integers the calibration wrote."""
    v = float(value)
    return int(v) if v.is_integer() else v
