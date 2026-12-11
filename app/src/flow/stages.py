"""The offline flow stages. Each takes a FlowSession plus optional explicit inputs and writes its own file.

Frames: everything a stage writes is in the arm base frame, metres (the forward-kinematics frame of
src/spatial/dofbot_kinematics.py). Map coordinates (map_cm) are only kept alongside for reference.

`scan` (the console path) and the offline `locate` / `build_map` / `plan` / `verify` are here. Execution belongs to
flow/execute.py (doc 55 流3/流4): `DryRun`, `Console`, `_settle`, `execute`, `_run_continuous` and `_correct_held`
were deleted from this module, and nothing in `flow/` imports it to run a plan any more. `OBSERVE`, `SIM_CONSOLE`
and `settle_settings` are defined in flow/constants.py and re-exported here for the callers that still read them
from `flow.stages`.
"""

from __future__ import annotations

import json
import math
import urllib.request
import sys
import time
from pathlib import Path
from typing import Callable, Sequence

ROOT = Path(__file__).resolve().parents[2]
for sub in ("", "pipeline", "tasks", "tools", "spatial", "vision"):
    p = str(ROOT / "src" / sub) if sub else str(ROOT / "src")
    if p not in sys.path:
        sys.path.insert(0, p)

import planning                                   # noqa: E402
import solve                                      # noqa: E402
from perception import blocks as PB               # noqa: E402
from planning.collision_map import CollisionMap   # noqa: E402

from .constants import OBSERVE, SIM_CONSOLE, settle_settings   # noqa: E402,F401  (re-exported)
from .session import FlowSession, load_json       # noqa: E402
from .timing import stage                         # noqa: E402


def _use_console(url: str | None) -> str:
    """Point console_step (and the modules that copy its BASE at import) at a console."""
    import console_step
    if url:
        console_step.BASE = url.rstrip("/")
    return console_step.BASE


_SIM: dict = {}


def _is_sim(url: str) -> bool:
    """Whether the console at `url` is the simulator, by what it says it is (/api/bootstrap status.mode), not
    by its port: a simulator on another port was taken for the real arm (2026-11-20) and its scans written into
    the real arm's records. A console that does not answer counts as the real arm (on-site confirmation)."""
    url = url.rstrip("/")
    if url not in _SIM:
        try:
            with urllib.request.urlopen(url + "/api/bootstrap", timeout=5) as r:
                _SIM[url] = json.loads(r.read()).get("status", {}).get("mode") == "simulation"
        except (OSError, ValueError):
            return False
    return _SIM[url]


def _confirm_onsite(url: str, confirm: Callable[[str], str] | None, what: str) -> None:
    if _is_sim(url):
        return
    ask = confirm or input
    answer = ask(f"{what} on the real arm ({url}). Is the area around the arm clear and someone on site? [yes/no] ")
    if str(answer).strip().lower() not in ("yes", "y", "是"):
        raise RuntimeError("not confirmed on site; nothing was sent")


# ------------------------------------------------------------------------------------------------ scan

@stage("scan")
def scan(sess: FlowSession, console: str | None = None, bins_design: str | None = None, really: bool = False,
         confirm: Callable[[str], str] | None = None, refine: bool = False,
         refine_near: Sequence[float] | None = None, observe: str | dict = "field",
         refine_max: int = 0, speed: float | None = None) -> dict:
    """Visit the poses of the observation script `observe` (config/observe/<name>.yaml, src/pipeline/observe.py;
    default the field scan) and save the views to <session>/scan/.
    Moves the arm: needs really=True, and an on-site confirmation unless the console is the simulator.

    `refine`: then, as the verified pipeline does (run.refine), one close view of every block only partly seen
    or weakly detected, the bins kept out of the look poses. A position off by ~1.5 cm across the jaw closes
    the pads on nothing (2026-11-20 simulator rounds, doc 34 §8). `refine_near` (base x, y): a close view of the
    blocks within 4 cm of it however well they were seen -- the retry after an empty grip."""
    url = _use_console(console)
    if not really:
        raise RuntimeError("scan moves the arm: pass really=True (CLI --really)")
    if isinstance(refine, dict):
        from .refine_options import validate
        validate(refine)
        if not _is_sim(url):
            raise RuntimeError('bounded refine candidate is simulation-only; hardware support pending')
    _confirm_onsite(url, confirm, "scan")
    import console_grasp as G
    import field_scan as FS
    if _is_sim(url):                     # the simulator's own logs, never the real arm's
        sim = ROOT / "data" / "sim"
        G.RUNS, G.PLAN, FS.RUNS = sim, sim / "plan.json", sim / "pipeline"
    run = sess.file("scan")
    FS.scan(run, script=observe, speed=speed)
    if bins_design and FS.has_bin_views(bins_design):
        FS.scan_bins(run, None, bins_design)
    refined = 0
    if refine or refine_near is not None:
        import run as R
        before = len(json.loads((run / "views.json").read_text(encoding="utf-8")))
        weak = R.needs_refine
        if refine_near is not None:
            def chosen(cube, _near=tuple(refine_near)):
                return math.dist(G.map_to_base(cube["map_cm"][0] / 100, cube["map_cm"][1] / 100), _near) < 0.04
            R.needs_refine = chosen
        try:
            with G.Session() as lease:
                if bins_design:
                    R.use_bins(R.locate_bins(run, bins_design))  # look poses keep off the bins; blocks in them are done
                scene = R.build_scene(run)
                R.use_registration(scene["registration"])
                if refine_max and not isinstance(refine, dict) and refine_near is None:
                    # 2026-12-04：近看是扫描耗时的大头（实机 5 个视角 175 s、约 35 s/个）。只补最弱的
                    # 前 N 块（score/coverage 升序），其余块用整场视角的结果；0 = 全补（原行为）。
                    weak_list = [c for c in scene["cubes"] if R.needs_refine(c)]
                    weak_list.sort(key=lambda c: (float(c.get("score") or 0.0), float(c.get("coverage") or 0.0)))
                    keep = {id(c) for c in weak_list[:int(refine_max)]}
                    R.needs_refine = lambda cube, _keep=keep: id(cube) in _keep
                if isinstance(refine, dict):
                    from pipeline.observation import refine_bounded
                    refine_bounded(run, scene, lease, refine)
                else:
                    R.refine(run, scene, lease)
        finally:
            R.needs_refine = weak
        refined = len(json.loads((run / "views.json").read_text(encoding="utf-8"))) - before
    views = json.loads((run / "views.json").read_text(encoding="utf-8"))
    out = dict(scan_dir=str(run), console=url, views=len(views), refine_views=refined,
               observe=observe if isinstance(observe, str) else observe.get("name"),
               bin_views=(run / "bin_views.json").exists())
    sess.log("scan", **out)
    return out


# ---------------------------------------------------------------------------------------------- locate

@stage("locate")
def locate(sess: FlowSession, scan_dir: str | Path | None = None, bins_design: str | None = None,
           apply_registration_yaw: bool = False, tuning=None) -> dict:
    """Views -> located.json: blocks (and bins) in the base frame with a position sigma.

    Blocks: src/perception/blocks.py (orthophoto + detector + stickers). Bins: src/perception/bins.py from the bin
    views, else their planned places."""
    import run as R
    t = tuning or planning.tuning.default()
    run_dir = Path(scan_dir) if scan_dir else sess.file("scan")
    scene = R.build_scene(run_dir)
    if (run_dir/'bounded_observation.json').exists():
        from pipeline.observation import weak
        for cube in scene.get('cubes', []):
            cube.update(position_source='scan', confirmation='uncertain' if weak(cube) else 'confirmed')
            if cube['confirmation'] == 'confirmed':
                cube['last_seen_at'] = time.time()
    found = R.locate_bins(run_dir, bins_design) if bins_design else None
    out = dict(scan_dir=str(run_dir), **PB.located(scene, t, found, apply_registration_yaw))
    objects = out["objects"]
    sess.save("located.json", out)
    sess.log("locate", scan_dir=str(run_dir), blocks=sum(o["kind"] == "block" for o in objects),
             bins=sum(o["kind"] == "bin" for o in objects), placed_by=out["placed_by"])
    return out


# ------------------------------------------------------------------------------------------------- map

@stage("map")
def build_map(sess: FlowSession, located=None, extra_boxes: Sequence[dict] = (), cell_m: float | None = None,
              tuning=None) -> CollisionMap:
    """located.json (+ extra boxes {name, centre_m, size_m, yaw_deg}) -> collision_map.json.
    Blocks are upright boxes; bins are their four walls and floor plate under one label."""
    loc = load_json(located) if located is not None else sess.load("located.json")
    m = solve.collision_map(loc, extra_boxes, cell_m, tuning)
    m.source = dict(made_by="flow.build_map", located=str(sess.file("located.json")) if located is None else "given",
                    t=time.time())
    m.save(sess.file("collision_map.json"))
    sess.log("map", objects=len(m.objects), shape=list(m.shape), cell_m=m.cell)
    return m


# ------------------------------------------------------------------------------------------------ plan

@stage("plan")
def plan(sess: FlowSession, task, cmap=None) -> dict:
    """Collision map + task (solve/pick_place.py) -> plan.json (pick, place, return MotionPlans)."""
    task, attempts = load_json(task), []
    src = cmap if cmap is not None else sess.file("collision_map.json")
    out = solve.plan(CollisionMap.load(src), task, attempts)
    for one in (*attempts, out):
        one["map"]["file"] = str(src) if isinstance(src, (str, Path)) else str(sess.file("collision_map.json"))
    if len(attempts) > 1:
        sess.save("plan.normal.json", attempts[0])
        sess.save("plan.fine.json", attempts[1])
    sess.save("task.json", attempts[-1]["task"])
    sess.save("plan.json", out)
    for one in attempts:
        sess.log("plan", ok=one["ok"], steps=len(one["steps"]), pick=one["task"]["pick"], to=one["task"]["to"],
                 reasons=one["reasons"][:3])
    return out


# ---------------------------------------------------------------------------------------------- verify

def verify(sess: FlowSession, after, before=None, plan_src=None, tolerance_m: float = 0.015) -> dict:
    """Compare a fresh located.json (`after`, from scan + locate after the run) with the one planned on:
    the picked block left its place; it is at the table destination (or no longer on the table, for a
    bin); every other block is where it was. Tolerance: tolerance_m on positions."""
    a = load_json(after)
    b = load_json(before) if before is not None else sess.load("located.json")
    p = load_json(plan_src) if plan_src is not None else sess.load("plan.json")
    key = p["task"]["pick"]
    picked = next(o for o in b["objects"] if o["id"] == key or o["name"] == key)
    blocks_after = [o for o in a["objects"] if o["kind"] == "block"]

    def near(xy, objs):
        best = min(objs, key=lambda o: math.dist(o["centre_m"], xy), default=None)
        return (best, math.dist(best["centre_m"], xy)) if best else (None, math.inf)

    checks = []
    o, d = near(picked["centre_m"], blocks_after)
    checks.append(dict(check="picked block left its place", ok=d > tolerance_m,
                       nearest_cm=None if o is None else round(d * 100, 2)))
    to = p["task"]["to"]
    place = next((q for q in p["plans"] if q["kind"] == "place"), None)
    if "table_m" in to and place and place["ok"]:
        want = [v / 100 for v in place["summary"]["target_base_cm"]]
        o, d = near(want, blocks_after)
        checks.append(dict(check="a block stands at the destination", ok=d <= tolerance_m,
                           offset_cm=None if o is None else round(d * 100, 2),
                           yaw_deg=None if o is None else o.get("yaw_deg")))
    else:
        n_before = sum(1 for q in b["objects"] if q["kind"] == "block")
        checks.append(dict(check="one block fewer on the table (it went into the bin)",
                           ok=len(blocks_after) == n_before - 1, before=n_before, after=len(blocks_after)))
    moved = []
    for q in b["objects"]:
        if q["kind"] != "block" or q is picked:
            continue
        o, d = near(q["centre_m"], blocks_after)
        if d > tolerance_m:
            moved.append(dict(name=q["name"], nearest_cm=None if o is None else round(d * 100, 2)))
    checks.append(dict(check="the other blocks stayed", ok=not moved, moved=moved))
    out = dict(ok=all(c["ok"] for c in checks), checks=checks, tolerance_cm=tolerance_m * 100,
               picked=picked["name"], to=to)
    sess.save("verify.json", out)
    sess.log("verify", ok=out["ok"], failed=[c["check"] for c in checks if not c["ok"]])
    return out
