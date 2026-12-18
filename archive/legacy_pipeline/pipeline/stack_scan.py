"""Stacked blocks on saved scans and on the arm: the field views, then the height views planned from them. The computing
(how high each block stands, which views tell it) is src/perception/stack.py since 2026-12-10; here are the scan
that moves the arm, the folders, and the command line.

    python3 src/pipeline/stack_scan.py scan [--console URL] [--bins DESIGN] [--out DIR]   # moves the arm
    python3 src/pipeline/stack_scan.py measure <run_dir> [--bins DESIGN] [--located out.json]
    python3 src/pipeline/stack_scan.py verify <run_dir> --layers 2 --map-cm 3,18.5 [--category kitchen]
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3] / "app"
ARCHIVE = Path(__file__).resolve().parents[1]
for _old in ("pipeline", "tasks", "tools", "adapters"):
    if str(ARCHIVE / _old) not in sys.path:
        sys.path.insert(0, str(ARCHIVE / _old))
for sub in ("", "spatial", "vision"):
    p = str(ROOT / "src" / sub) if sub else str(ROOT / "src")
    if p not in sys.path:
        sys.path.insert(0, p)

import scene as S  # noqa: E402
from perception import stack as _K  # noqa: E402
from perception.paths import Guard  # noqa: E402
from perception.stack import (BIN_FLOOR_M, BLOCK, COVERED_SIGMA_YAW_DEG, DET_CONF, LEVELS, MAX_HEIGHT_VIEWS, Box, Hyp,  # noqa: E402,F401
                              Solver, View, columns, cube_corners, verify_known_views, views_of, z_centre)


def _guard() -> Guard:
    """What console_grasp keeps clear of right now."""
    import console_grasp as G
    return Guard(G.TABLE_Z, G.KEEP_OUT, list(G.OBSTACLES))


def _bins(run: Path, design: str | None):
    if not design:
        return None
    import run as R
    with contextlib.redirect_stdout(io.StringIO()):
        return R.locate_bins(Path(run), design)


def load(run: Path, conf: float = DET_CONF, detector=None):
    """(Scan, views) of a run: the scene's registration and camera poses (bundle), detector boxes per view."""
    scan = S.Scan(run)
    scan.register()
    scan.camera_poses()
    return scan, views_of(scan, conf, detector)


def bins_in_map(scan, design: str | None, run: Path) -> list[dict]:
    """The bins of `design` (found from bin views, else their planned places) in the scan's map frame."""
    return _K.bins_in_map(scan, _bins(run, design))


def measure(run: Path, bins_design: str | None = None, roi: bool = True, detector=None) -> dict:
    """Every block of a run with its level and support, in map coordinates; written to <run>/stack_scene.json."""
    res = dict(run=str(run), **_K.measure(*load(run, detector=detector), _bins(run, bins_design), roi))
    (Path(run) / "stack_scene.json").write_text(json.dumps(res, indent=1, ensure_ascii=False, default=_plain))
    return res


def _plain(o):
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(type(o))


def located(scene: dict, run: Path, tuning=None, bins_design: str | None = None) -> dict:
    """stack_scene -> located.json in flow.stages.locate's format."""
    from planning import tuning as PT
    return dict(scan_dir=str(run), **_K.located(scene, tuning or PT.default(), _bins(run, bins_design)))


def plan_views(cols, base_T_map, current, bins=(), max_views: int = MAX_HEIGHT_VIEWS, min_baseline_m: float = 0.0) -> list[dict]:
    return _K.plan_views(cols, base_T_map, current, _guard(), bins, max_views, min_baseline_m)


def plan_known_views(layers: int, map_cm, base_T_map, current, bins=(), max_views: int = 3) -> list[dict]:
    return _K.plan_known_views(layers, map_cm, base_T_map, current, _guard(), bins, max_views)


def column_obstacles(cols, base_T_map, bins=()) -> list:
    return _K.column_obstacles(cols, base_T_map, _guard().table_z, bins)


def path_ok(a, b) -> bool:
    return _guard().passable(a, b)


def scan(run: Path | None = None, console: str | None = None, bins_design: str | None = None,
         field_poses=None, plan_only: bool = False) -> Path:
    """Field views, then height views planned from them; all in <run>/views.json (height views marked
    purpose "height"). Moves the arm."""
    import console_grasp as G
    import console_step as CS
    import field_scan as FS
    if console:                     # console_grasp and field_scan copy console_step.BASE at import
        CS.BASE = G.BASE = FS.BASE = console.rstrip("/")
    try:
        sim = CS.call("/api/bootstrap").get("status", {}).get("mode") == "simulation"
    except Exception:               # noqa: BLE001  -- no answer: treat as the real arm
        sim = False
    if sim:                         # the simulator's own logs, never the real arm's (as flow.stages.scan)
        G.RUNS, G.PLAN = ROOT / "data" / "sim", ROOT / "data" / "sim" / "plan.json"
    run = Path(run or ROOT / "data" / ("sim" if sim else "runs") / "stack_scan" / time.strftime("%Y%m%d_%H%M%S"))
    run.mkdir(parents=True, exist_ok=True)
    poses = [list(p) for p in (field_poses or FS.SCAN_POSES)]
    views = []
    rel = str(run.relative_to(ROOT)) if run.is_relative_to(ROOT) else str(run)
    with G.lease(None) as sess:
        j5 = G.ROLL_ZERO

        def take(pose, purpose, extra=None):
            try:
                G.move_to(sess, pose, j5)
            except G.ConsoleError as e:            # PathBlocked or a refused path: the other views still count
                G.log("stack_view_skipped", run=rel, pose=pose, purpose=purpose, reason=str(e))
                return
            jpeg, s = FS.frame_at_rest(board=False)
            name = f"view_{len(views):02d}.jpg"
            (run / name).write_bytes(jpeg)
            views.append(dict(image=name, readback=s["pose"], command=pose + [j5], purpose=purpose, t=time.time(),
                              **(extra or {})))
            (run / "views.json").write_text(json.dumps(views, indent=1, ensure_ascii=False))
            G.log("stack_view", run=rel, view=len(views) - 1, pose=s["pose"], purpose=purpose)

        def solve_columns():
            sc, vs = load(run)
            bs = bins_in_map(sc, bins_design, run)
            so = Solver(vs, bs)
            return sc, bs, columns(so, so.hypotheses())

        # the field views as the field scan takes them (the low ones put the gripper ~5 cm over the map's near strip:
        # a stack standing there would be in their way, as in the field scan itself -- doc 41 §6). Holding them
        # back until the high views' block places were obstacles skipped 2-3 of the 3 low views in every one of the
        # 7 sim cases, lost blocks near the base and once left no way to any height view (2026-11-21).
        saved = list(G.OBSTACLES)
        try:
            for p in poses:
                take(p, "field")
            scan_, bins, cols = solve_columns()
            here = G.status()["pose"]
            plan = plan_views(cols, scan_.base_T_map, here, bins)
            (run / "height_plan.json").write_text(json.dumps(dict(
                columns=[{str(k): [round(float(x) * 100, 2) for x in v] for k, v in c["levels"].items()} for c in cols],
                views=plan), indent=1))
            if not plan_only:
                G.set_obstacles(saved + column_obstacles(cols, scan_.base_T_map, bins))
                for p in plan:
                    take(p["pose"], "height", dict(gain=p["gain"]))
        finally:
            G.set_obstacles(saved)
    return run


def verify_known(run: Path, layers: int, map_cm, category: str | None = None) -> dict:
    """Saved images -> derived known_level.json, without motion or multi-level hypothesis search."""
    run = Path(run)
    _, views = load(run)
    result = verify_known_views(views,layers,map_cm,category)
    (run/'known_level.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return result


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("scan", help="field + height views (moves the arm), then measure")
    s.add_argument("--console")
    s.add_argument("--bins")
    s.add_argument("--out", type=Path)
    s.add_argument("--located", type=Path)
    m = sub.add_parser("measure", help="offline: a run's views -> stack_scene.json (+ located.json)")
    m.add_argument("run", type=Path)
    m.add_argument("--bins")
    m.add_argument("--located", type=Path)
    m.add_argument("--no-roi", action="store_true")
    v = sub.add_parser('verify',help='offline: only verify the known top layer in saved current views')
    v.add_argument('run',type=Path)
    v.add_argument('--layers',type=int,required=True)
    v.add_argument('--map-cm',required=True,help='expected tower centre x,y in map centimetres')
    v.add_argument('--category')
    a = ap.parse_args(argv)
    if a.cmd == 'verify':
        result = verify_known(a.run,a.layers,[float(x) for x in a.map_cm.split(',')],a.category)
        print(json.dumps(result,ensure_ascii=False,indent=2))
        return 0 if result['result']=='confirmed' else 1
    run = scan(a.out, a.console, a.bins) if a.cmd == "scan" else a.run
    res = measure(run, a.bins, roi=not getattr(a, "no_roi", False))
    for b in res["blocks"]:
        print(f"{b['name']:4s} level {b['level']} bottom {b['bottom_cm']:4.1f} cm  map ({b['map_cm'][0]:6.2f}, "
              f"{b['map_cm'][1]:6.2f})  yaw {b['yaw_deg']:6.1f}  {b['category'] or '?':10s} views {b['views']} "
              f"score {b['score']:.2f} alt {b['alt']} support {b['support']}{' inferred' if b['inferred'] else ''}"
              f"{' in ' + b['in_bin'] if b['in_bin'] else ''}")
    if a.located:
        loc = located(res, run, bins_design=a.bins)
        a.located.write_text(json.dumps(loc, indent=1, ensure_ascii=False, default=_plain))
        print("wrote", a.located)
    return 0


if __name__ == "__main__":
    sys.exit(main())
