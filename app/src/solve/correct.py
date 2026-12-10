"""At a set-down pose, before letting go: the small move that puts the held block where the plan meant it to be."""
from __future__ import annotations

from typing import Sequence

import planning
from planning import correct as CR

EXTRA_DEG = 3.0          # planning_tuning.json execute.extra_deg wins


def correct(plan: dict, cmap, command: Sequence[float], readback: Sequence[float],
            grip_readback: Sequence[float] | None = None, extra_deg: float | None = None) -> dict:
    """One nudge, checked against the map: {goal, send, error_mm, moved_deg, held_model, reason}. `goal` is where the
    joints must stand for the block to be on target, `send` the command that gets them there: servos that stop short
    do not move for a fraction of a degree, so it goes past by the error left, at most `extra_deg`. Both are None, with
    a `reason`, when nothing is to be done or nothing safe can be.

    Where the block is in the fingers comes from the grip's readback when there is one: the pads closed where the
    servos really stood, not where the plan put them, and the block sits that much higher or lower between them. The
    planned set-down pose meant the planned model's block centre; the target is that point, reached with the block as
    it is really held."""
    none = dict(goal=None, send=None, error_mm=None, moved_deg=None, held_model=None)
    pick = next((q for q in plan["plans"] if q["kind"] == "pick"), None)
    place = next((q for q in plan["plans"] if q["kind"] == "place"), None)
    held_d = ((pick or {}).get("summary") or {}).get("held_block")
    if held_d is None:
        return dict(none, reason="the plan has no held block model")
    planned = CR.held_from_summary(held_d)
    held, model = planned, "planned grasp"
    tg = pick["summary"].get("target") or {}
    if grip_readback is not None and "x_cm" in tg:
        table_z = pick["summary"].get("table_z_cm", 0.0) / 100
        side = tg.get("size_mm", 30.0) / 1000
        centre = [tg["x_cm"] / 100, tg["y_cm"] / 100, table_z + tg.get("bottom_cm", 0.0) / 100 + side / 2]
        held, model = CR.GR.held_from_grasp(list(grip_readback[:5]), side, centre), "grip readback"
    r = CR.reach(CR.centre(command, planned), readback, held)
    out = dict(none, error_mm=r["error_mm"], held_model=model)
    if not r["applied"]:
        return dict(out, reason=r["reason"])
    w = planning.world(cmap, overrides=plan["task"].get("tuning"))
    label = pick["summary"].get("target_label")
    w = w.without(label) if label else w
    dest = (place or {}).get("summary", {}).get("destination", {})
    if dest.get("on"):
        o = w.cmap.object(dest["on"])
        w = w.without(o["id"]).with_extra(w.cmap.object_box(o["id"], w.tuning.table_z), w.tuning.target_touch())
    most = float(w.tuning.raw.get("execute", {}).get("extra_deg", EXTRA_DEG) if extra_deg is None else extra_deg)
    goal = [b + m for b, m in zip(readback[:4], r["moved_deg"])] + [float(readback[4])]
    send = [g + max(-most, min(most, g - b)) for g, b in zip(goal[:4], readback[:4])] + [goal[4]]
    bad = next((c for c in (CR.lower_ok(w, readback, q, held) for q in (goal, send)) if not c.ok), None)
    if bad is not None:
        return dict(out, reason=f"nudge refused: {bad.failed()}")
    return dict(out, goal=goal, send=send, moved_deg=r["moved_deg"], reason=None)
