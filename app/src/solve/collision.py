"""located.json objects -> the collision map the planner checks against."""
from __future__ import annotations

from typing import Sequence

import planning
from planning import config as PC
from planning import scene as PS
from planning.collision_map import CollisionMap


def collision_map(located: dict, extra_boxes: Sequence[dict] = (), cell_m: float | None = None,
                  tuning=None) -> CollisionMap:
    """Blocks are upright boxes; bins are their four walls and floor plate under one label; `extra_boxes`:
    {name, centre_m, size_m, yaw_deg}."""
    t, loc = tuning or planning.tuning.default(), located
    m = CollisionMap.empty(cell_m=cell_m or float(t.map.get("cell_m", 0.0025)), table_z_m=t.table_z)
    # bins first, then blocks from the bottom up: what stands on something keeps it as the cell's "under"
    order = sorted(loc["objects"], key=lambda o: (o["kind"] != "bin", float(o.get("bottom_m", 0.0))))
    for o in order:
        if o.get("noise"):                 # a scan-noise detection (steps.scan min_views): not an obstacle either
            continue
        meta = {k: v for k, v in o.items() if k in ("id", "name", "kind", "class", "centre_m", "size_m", "yaw_deg",
                                                    "sigma_xy_m", "sigma_yaw_deg", "design", "bottom_m")}
        cx, cy = o["centre_m"]
        if o["kind"] == "bin":
            boxes = PS.bin_boxes((cx, cy), o.get("yaw_deg", 0.0), o["name"], o.get("design", PC.BINS_NAME))
        else:
            sx, sy, sz = o["size_m"]
            z0 = t.table_z + float(o.get("bottom_m", 0.0))     # bottom_m: on a block (0.03), in a bin (0.002)
            boxes = [PS.Box(o["kind"], o["name"], (cx, cy, z0 + sz / 2), (sx / 2, sy / 2, sz / 2),
                            o.get("yaw_deg", 0.0))]
        m.add_object(boxes, meta)
    for i, e in enumerate(extra_boxes):
        sx, sy, sz = e["size_m"]
        b = PS.Box(e.get("kind", "obstacle"), e.get("name", f"extra{i + 1}"),
                   (e["centre_m"][0], e["centre_m"][1], t.table_z + sz / 2), (sx / 2, sy / 2, sz / 2), e.get("yaw_deg", 0.0))
        m.add_object([b], dict(name=b.name, kind=b.kind, centre_m=list(e["centre_m"]), size_m=list(e["size_m"]),
                               yaw_deg=e.get("yaw_deg", 0.0)))
    return m
