"""The computing module: the one way in to perception/ and planning/ (docs/current/54 section 3.6). The same code runs
on the computer and on the board; nothing here talks to the arm, the network or a file of a session.

    scene          pictures + readbacks (+ the board's detections) -> blocks and bins in the base frame
    look_pose      the pose that shows one block whole
    height_views   the poses that tell how high blocks stand (stacks)
    collision_map  blocks and bins -> the map the planner checks against
    plan           map + what goes where -> the steps, or why there are none
    correct        at a set-down: the small move that puts the held block where it was meant to be

Positions are metres in the arm base frame, joints are servo degrees. Results are plain dicts that go through JSON,
except the collision map, which has its own to_dict / load."""
from __future__ import annotations

import sys
from pathlib import Path
from typing import Sequence

_SRC = Path(__file__).resolve().parents[1]
for _p in (str(_SRC), str(_SRC / "spatial"), str(_SRC / "vision")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import planning  # noqa: E402
from perception import bins as _bins, blocks as _blocks, look as _look, stack as _stack  # noqa: E402
from perception.paths import Guard  # noqa: E402
from perception.scan import Scan  # noqa: E402

from .collision import collision_map  # noqa: E402,F401
from .correct import correct  # noqa: E402,F401
from .pick_place import plan  # noqa: E402,F401


def _found(scan_views: Sequence[dict], design, table_z: float):
    """The bins: `design` a BinSet already found, a design's name, or None."""
    if design is None or isinstance(design, _bins.BinSet):
        return design
    found = _bins.BinSet(design)
    return _bins.find(list(scan_views), found, table_z) if scan_views else found


def scene(views: Sequence[dict], bins=None, bin_views: Sequence[dict] = (), stacked: bool = False, tuning=None,
          detector=None) -> dict:
    """Blocks and bins in the base frame, from views [{image: BGR array, readback: [J1..J6], detections?: [{category,
    conf, bbox}], official?: [...]}]. `bins`: a design's name, its bins found by their codes in `bin_views`, else
    taken at their planned places. `stacked`: blocks may stand on blocks -- each then has level, bottom_m, support.
    A view that brings `detections` (the board's model, at confidence 0.3 or lower) is not run through the model
    here."""
    t = tuning or planning.tuning.default()
    found = _found(bin_views, bins, Guard.from_limits().table_z)
    scan = Scan(views=list(views))
    if stacked:
        scan.register()
        scan.camera_poses()
        return _stack.located(_stack.measure(scan, _stack.views_of(scan, detector=detector), found), t, found)
    return _blocks.located(_blocks.build(scan, detector=detector)[0], t, found)


def bin_obstacles(located: dict) -> list:
    """The bins of a scene as things to keep the fingers out of while looking around, for look_pose."""
    import math
    table_z, out = Guard.from_limits().table_z, []
    for o in located["objects"]:
        if o["kind"] == "bin":
            a, (sx, sy, sz) = math.radians(o["yaw_deg"]), o["size_m"]
            out.append(([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]],
                        [*o["centre_m"], table_z + sz / 2], [sx / 2, sy / 2, sz / 2]))
    return out


def look_pose(centre_m: Sequence[float], current: Sequence[float], obstacles=()) -> list[int] | None:
    """J1-J4 that show the whole block standing at `centre_m`, reachable straight from `current`; None when none."""
    return _look.look_pose(centre_m[0], centre_m[1], current, Guard.from_limits(obstacles=obstacles))


def height_views(views: Sequence[dict], current: Sequence[float], bins=None, bin_views: Sequence[dict] = (),
                 obstacles=(), max_views: int = _stack.MAX_HEIGHT_VIEWS, detector=None) -> list[dict]:
    """[{pose, gain}]: where to look from next, so that each block's height can be told (scene with stacked=True)."""
    guard = Guard.from_limits(obstacles=obstacles)
    scan = Scan(views=list(views))
    scan.register()
    scan.camera_poses()
    in_map = _stack.bins_in_map(scan, _found(bin_views, bins, guard.table_z))
    solver = _stack.Solver(_stack.views_of(scan, detector=detector), in_map)
    return _stack.plan_views(_stack.columns(solver, solver.hypotheses()), scan.base_T_map, list(current), guard,
                             in_map, max_views)
