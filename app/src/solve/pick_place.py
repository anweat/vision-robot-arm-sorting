"""Collision map + "pick this, put it there" -> the steps, or why there are none."""
from __future__ import annotations

import copy
import math

import planning
from planning import config as PC
from planning import planner as PP
from planning import release as RL
from planning import scene as PS
from planning.collision_map import CollisionMap
from planning.grasp import Target
from planning.release import Destination
from planning.tuning import _merge as merge

OBSERVE = [90, 105, 5, 5, 92]


def plan(m: CollisionMap, task: dict, attempts: list | None = None) -> dict:
    """Normal search, then an explicitly enabled finer pitch search on failure; checks stay identical. `attempts`
    (a list) receives what each search gave.

    task: {"pick": <object id or name>,
           "to": {"bin": <object>, "mode": "set" | "drop"}     set (default): lowered inside the walls as far as
                                                                 the gripper fits; drop: let go above the rim
                 | {"stack_on": <block>}                         set down on that block, faces aligned with it
                 | {"table_m": [x, y], "yaw_deg": null},
           "start": [J1..J5] (default the observe pose), "start_j6": 30, "return_to": [J1..J5] | null,
           "tuning": {overrides of config/planning_tuning.json}}"""
    attempts = [] if attempts is None else attempts
    requested = copy.deepcopy(task)
    first = once(m, requested)
    attempts.append(first)
    fine = first["tuning"]["values"].get("search", {}).get("fine_retry", {})
    if first["ok"] or not fine.get("enabled", False):
        return first
    refined = copy.deepcopy(requested)
    search = dict(pitch_step_deg=fine["pitch_step_deg"], pitch_max_tried=fine["pitch_max_tried"],
                  grasp_candidate_limit=fine["grasp_candidate_limit"], fine_retry=dict(enabled=False))
    refined["tuning"] = merge(refined.get("tuning", {}), dict(search=search))
    second = once(m, refined)
    attempts.append(second)
    out = dict(second, requested_task=requested)
    out["planning_attempts"] = [dict(search="normal", ok=first["ok"], reasons=first["reasons"], timing=first["timing"]),
                                dict(search="fine_pitch", ok=out["ok"], reasons=list(out["reasons"]), timing=dict(out["timing"]))]
    out["timing"] = {key: first["timing"].get(key, 0) + second["timing"].get(key, 0)
                     for key in set(first["timing"]) | set(second["timing"])}
    return out


def once(m: CollisionMap, task: dict) -> dict:
    w = planning.world(m, overrides=task.get("tuning"))
    t = w.tuning
    start = list(task.get("start") or OBSERVE)
    target = Target.from_map(m, task["pick"], t.table_z)
    dest = destination(m, t, task["to"], target)
    timing = {}
    pick, place = PP.plan_pick_and_place(w, start, target, dest, float(task.get("start_j6", 30)),
                                         avoid_j5=[float(v) for v in task.get("avoid_j5", ())], timing=timing)
    out = dict(task=task, ok=False, tuning=t.to_dict(), map=dict(objects=len(m.objects), shape=list(m.shape),
                                                                 source=m.source),
               plans=[pick.to_dict()], timing=timing)
    if pick.ok:
        wp = w.without(target.label)
        out["plans"].append(place.to_dict())
        if place.ok:
            ret = task.get("return_to", start)
            if ret:
                # the way back keeps the clearances the release was planned with (planner.plan_place tiers),
                # and the block just set down is between the open fingers at the back-off pose: it gets the
                # touch margin there, as plan_place's own back-off step gives it
                after = PP.touching(wp) if place.summary.get("place_tier") == "touching" else wp
                after = RL.world_for(after, dest)
                if dest.mode == "set":
                    rel = place.summary["release"]
                    c = rel["block_centre_cm"]
                    after = after.with_extra(PS.Box("block", "placed", (c[0] / 100, c[1] / 100, c[2] / 100),
                                                    (target.size / 2,) * 3, rel["block_yaw_deg"]), t.target_touch())
                back = PP.plan_transit(after, place.end, ret, place.steps[-1].j6)
                out["plans"].append(back.to_dict())
                out["ok"] = back.ok
            else:
                out["ok"] = True
    out["steps"] = [dict(plan=p["kind"], index=i, **s) for p in out["plans"] for i, s in enumerate(p["steps"])]
    out["reasons"] = [r for p in out["plans"] if not p["ok"] for r in p["reasons"]]
    return out


def destination(m: CollisionMap, t, to: dict, target: Target | None = None) -> Destination:
    """A task's "to" -> release.Destination (base frame, heights from the map)."""
    side = target.size if target is not None else PC.BLOCK
    if "bin" in to:
        b = m.object(to["bin"])
        mode = to.get("mode", "set")
        rim = t.table_z + b["size_m"][2]
        if mode == "drop":
            return Destination(b["centre_m"][0], b["centre_m"][1], None, rim, b.get("name", "bin"), mode="drop")
        x, y, top = bin_spot(m, b, side)
        return Destination(x, y, None, rim, b.get("name", "bin"), support_z=t.table_z + top, mode="set")
    if "stack_on" in to:
        o = m.object(to["stack_on"])
        if o.get("kind", "block") != "block":
            raise ValueError(f"stack_on: {o.get('name')} is a {o.get('kind')}, not a block")
        box = m.object_box(o["id"], t.table_z)
        return Destination(o["centre_m"][0], o["centre_m"][1], float(o.get("yaw_deg") or 0.0), None,
                           f"on {o.get('name', o['id'])}", support_z=box.top, mode="set", support=box,
                           support_label=o["id"])
    return Destination(to["table_m"][0], to["table_m"][1], to.get("yaw_deg"), None, "table")


BIN_SPOT_STEP_M = 0.01
BIN_WALL_M = 0.002          # acrylic bins: 2 mm walls (bins_acrylic_v2_pair.json geometry_mm.thickness)


def bin_spot(m: CollisionMap, b: dict, side: float) -> tuple[float, float, float]:
    """Where in a bin to set a block down: the spot inside the walls (a block's half side plus 5 mm off
    them) whose floor is lowest -- the bare plate before anything already in the bin, the middle first.
    Returns (x, y, surface height above the table)."""
    inner = min(b["size_m"][:2]) - 2 * BIN_WALL_M
    reach = max(0.0, inner / 2 - side / 2 - 0.005)
    yaw = math.radians(float(b.get("yaw_deg", 0.0)))
    best = None
    n = int(reach / BIN_SPOT_STEP_M)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            lx, ly = i * BIN_SPOT_STEP_M, j * BIN_SPOT_STEP_M
            x = b["centre_m"][0] + math.cos(yaw) * lx - math.sin(yaw) * ly
            y = b["centre_m"][1] + math.sin(yaw) * lx + math.cos(yaw) * ly
            top = m.top_under(x, y, side / 2, math.degrees(yaw))
            key = (round(top, 3), math.hypot(lx, ly))
            if best is None or key < best[0]:
                best = (key, x, y, top)
    return best[1], best[2], best[3]
