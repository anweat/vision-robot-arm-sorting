"""Every computation of the new flow on recorded scans, offline: the answers, to compare two versions of the code, and
how long each took. Nothing moves and the scans are copied, not written to.

    uv run --with 'opencv-python==4.10.0.84' --with 'numpy<2' --with onnxruntime python dev/tools/solve_replay.py \
        --out before.json [data/runs/pipeline/<run> ...] [--bins bins_acrylic_v2_pair] [--looks 2]
    python3 dev/tools/solve_replay.py --compare before.json after.json

Per scan: locate (blocks and bins), the collision map, a plan for every block (into its bin with --bins, else back where
it stood), look poses for the first blocks, the stacked-block scene and the height views it asks for. --compare prints
the largest difference of each kind and exits 1 when any is above the limits of docs/current/54 section 3.6.
--map (or ARM_MAP) must name the sheet the scans were taken on; without either, the computing parameters' sheet is used.
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
import math
import os
import platform
import shutil
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
APP = Path(os.environ.get("ARM_APP", ROOT / "app"))
OBSERVE = [90, 105, 5, 5, 92]
LIMITS = dict(xy_mm=2.0, yaw_deg=2.0, joint_deg=0.1)      # docs/current/54 section 3.6


def _stack_inputs(run: Path, bins: str | None):
    """Scan, views and bins for perception/stack (what stack_scan.load and console_grasp used to return)."""
    from perception import blocks as PB
    from perception import stack as S
    from perception.paths import Guard
    from perception.scan import Scan
    scan = Scan(Path(run))
    scan.register()
    scan.camera_poses()
    found = PB.BinSet(bins) if bins else None
    if found is not None and (Path(run) / "bin_views.json").exists():
        PB.locate_run(Path(run), found, Guard.from_limits().table_z)
    return scan, S.views_of(scan, S.DET_CONF), found


def replay(scan: Path, work: Path, bins: str | None, looks: int) -> dict:
    sys.path[:0] = [str(APP / "src")] if str(APP / "src") not in sys.path else []
    from flow import stages as ST
    from flow.session import FlowSession
    from perception import stack as S
    from perception.paths import Guard
    import solve
    run = work / scan.name
    run.mkdir(parents=True)
    for f in scan.iterdir():
        if f.suffix == ".jpg" or f.name in ("views.json", "bin_views.json"):
            shutil.copy(f, run / f.name)
    sess, took, out = FlowSession(work / f"{scan.name}_flow"), {}, dict(views=len(json.loads((run / "views.json").read_text())))

    def timed(name, fn, *a, **kw):
        t = time.perf_counter()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                return fn(*a, **kw)
        finally:
            took[name] = round(took.get(name, 0) + time.perf_counter() - t, 3)

    try:
        loc = timed("locate", ST.locate, sess, scan_dir=run, bins_design=bins)
    except Exception as exc:                                    # noqa: BLE001  a scan it cannot read is an answer too
        return dict(out, error=f"{type(exc).__name__}: {exc}", took_s=took)
    blocks = [o for o in loc["objects"] if o["kind"] == "block"]
    out["objects"] = [{k: o.get(k) for k in ("name", "kind", "class", "centre_m", "yaw_deg", "sigma_xy_m", "score",
                                             "views", "class_source")} for o in loc["objects"]]
    m = timed("map", ST.build_map, sess)
    out["map_sha"] = hashlib.sha256(m.height.tobytes()).hexdigest()[:16]
    out["plans"] = []
    target = next((o["name"] for o in loc["objects"] if o["kind"] == "bin"), None)
    for b in blocks:
        to = dict(bin=target) if target else dict(table_m=b["centre_m"], yaw_deg=None)
        p = timed("plan", ST.plan, sess, dict(pick=b["name"], to=to, start=OBSERVE, start_j6=30))
        out["plans"].append(dict(pick=b["name"], ok=p["ok"], reasons=p["reasons"][:2],
                                 steps=[[s["plan"], s["name"], [round(float(v), 3) for v in s["command"]]] for s in p["steps"]]))
    out["looks"] = []
    for b in blocks[:looks]:
        out["looks"].append(timed("look_pose", solve.look_pose, b["centre_m"], OBSERVE))
    scan_, views, found = _stack_inputs(run, bins)
    sc = timed("stack_measure", S.measure, scan_, views, found)
    out["stack"] = [{k: b[k] for k in ("level", "map_cm", "yaw_deg", "category", "score")} for b in sc["blocks"]]

    def heights():
        in_map = S.bins_in_map(scan_, found)
        sol = S.Solver(views, in_map)
        return S.plan_views(S.columns(sol, sol.hypotheses()), scan_.base_T_map, OBSERVE,
                            Guard.from_limits(), in_map)
    out["height_views"] = [v["pose"] for v in timed("stack_plan_views", heights)]
    return dict(out, took_s=took)


def _yaw_off(a: float, b: float) -> float:
    return abs((a - b + 45) % 90 - 45)


def compare(a: dict, b: dict) -> bool:
    worst, wrong = dict(xy_mm=0.0, yaw_deg=0.0, joint_deg=0.0), []
    for name in sorted(set(a["scans"]) | set(b["scans"])):
        p, q = a["scans"].get(name), b["scans"].get(name)
        if not p or not q or p.get("error") != q.get("error"):
            wrong.append(f"{name}: only in one, or a different error")
            continue
        if p.get("error"):
            continue
        for key, xy, unit in (("objects", "centre_m", 1000), ("stack", "map_cm", 10)):
            if [(o.get("class"), o.get("category"), o.get("level")) for o in p[key]] != \
                    [(o.get("class"), o.get("category"), o.get("level")) for o in q[key]]:
                wrong.append(f"{name}: {key} differ in number, class or level")
                continue
            for o, r in zip(p[key], q[key]):
                worst["xy_mm"] = max(worst["xy_mm"], math.dist(o[xy], r[xy]) * unit)
                worst["yaw_deg"] = max(worst["yaw_deg"], _yaw_off(o["yaw_deg"], r["yaw_deg"]))
        for key in ("looks", "height_views"):
            if p[key] != q[key]:
                wrong.append(f"{name}: {key} {p[key]} / {q[key]}")
        if [(x["pick"], x["ok"], [s[:2] for s in x["steps"]]) for x in p["plans"]] != \
                [(x["pick"], x["ok"], [s[:2] for s in x["steps"]]) for x in q["plans"]]:
            wrong.append(f"{name}: plans differ in outcome or steps")
            continue
        for x, y in zip(p["plans"], q["plans"]):
            for s, t in zip(x["steps"], y["steps"]):
                worst["joint_deg"] = max(worst["joint_deg"], max(abs(u - v) for u, v in zip(s[2], t[2])))
    print("largest difference:", {k: round(v, 4) for k, v in worst.items()}, " limits:", LIMITS)
    print("\n".join(wrong) or "same blocks, classes, plan outcomes, look poses and height views")
    stages = sorted({k for r in (a, b) for s in r["scans"].values() for k in s["took_s"]})
    for s in stages:
        x, y = (sum(v["took_s"].get(s, 0) for v in r["scans"].values()) for r in (a, b))
        print(f"  {s:18s} {x:8.1f} s -> {y:8.1f} s" + (f"   x{x / y:.1f}" if y > 0 else ""))
    return not wrong and all(worst[k] <= LIMITS[k] for k in LIMITS)


def freeze(scan: Path, out_root: Path) -> Path:
    """Copy one scan and write the detector's boxes into each view's `detections`, so both sides read the same
    boxes instead of their own model (doc 55 board task 1)."""
    sys.path[:0] = [str(APP / "src")] if str(APP / "src") not in sys.path else []
    from perception import blocks as PB
    from perception.scan import Scan
    dst = out_root / scan.name
    dst.mkdir(parents=True, exist_ok=True)
    for f in scan.iterdir():
        if f.suffix in (".jpg", ".json"):
            shutil.copy(f, dst / f.name)
    s = Scan(dst)
    rows = json.loads((dst / "views.json").read_text(encoding="utf-8"))
    for i, row in enumerate(rows):
        row["detections"] = [{k: d[k] for k in ("category", "conf", "bbox")}
                             for d in PB.detections(s, i, PB.LOWEST_CONF)]
    (dst / "views.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    return dst


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("scans", nargs="*", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--bins")
    p.add_argument("--looks", type=int, default=2)
    p.add_argument("--map", default=os.environ.get("ARM_MAP"),
                   help="printed map the scans were taken on (default: ARM_MAP, else the site file, else "
                        "motion_planning.json's map)")
    p.add_argument("--compare", nargs=2, type=Path)
    p.add_argument("--freeze-detections", type=Path,
                   help="copy the scans under this directory and write each view's detections")
    a = p.parse_args(argv)
    if a.freeze_detections:
        for s in a.scans:
            print("frozen", freeze(s, a.freeze_detections), flush=True)
        return 0
    if a.compare:
        return 0 if compare(*(json.loads(f.read_text()) for f in a.compare)) else 1
    scans = a.scans or sorted(f.parent for f in (ROOT / "data" / "runs" / "pipeline").glob("*/views.json"))
    sys.path[:0] = [str(APP / "src")] if str(APP / "src") not in sys.path else []
    from params import compute
    compute.use(map=a.map)
    res = dict(node=platform.node(), map=compute.map_name(), bins=a.bins, scans={})
    with tempfile.TemporaryDirectory() as tmp:
        for s in scans:
            r = res["scans"][s.name] = replay(s, Path(tmp), a.bins, a.looks)
            print(s.name, r.get("error") or f"{len(r['objects'])} objects, {sum(x['ok'] for x in r['plans'])}/{len(r['plans'])} plans",
                  r["took_s"], flush=True)
    if a.out:
        a.out.write_text(json.dumps(res, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
