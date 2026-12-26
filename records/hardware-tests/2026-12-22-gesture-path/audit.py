"""Read-only, offline audit of a saved gesture pose. In-memory SimArm only, no hardware or network."""
import argparse
import csv
import json
import math
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--repo", type=Path, default=HERE.parents[2])
parser.add_argument("--out", type=Path, required=True)
args = parser.parse_args()
src = args.repo.resolve() / "app/src"
sys.path[:0] = [str(src), str(src / "teleop")]
import core
import motion_policy
import planning
import safe_arm
from planning import checks, gripper
from planning.collision_map import CollisionMap
from interact.gesture_wait import waiting

cfg = safe_arm.load_config(safe_arm.DEFAULT_CONFIG)
runtime = motion_policy.runtime_config(cfg)
speed_range = motion_policy.speed_range(cfg["motion"])
runtime["motion"] = motion_policy.motion_for(speed_range[2], cfg["motion"])
step = cfg["motion"]["max_step_deg"]
world = planning.world(CollisionMap.empty())
keep = safe_arm.workspace.load_keep_out(cfg)
poses = cfg["named_poses"]
source = HERE.parent / "2026-12-22-gesture-recheck/recovered-joints.log"
readings = [json.loads(line)["pose"] for line in source.read_text("utf8").splitlines()
            if line.startswith("{")]
assert len(readings) == 2 and readings[0] == readings[1]
actual = readings[0]


def intervals(q, limits):
    """Per-axis intersection of a first step from measured q and inclusive limits."""
    result = {}
    for j, v in enumerate(q, 1):
        lo, hi = limits[j]
        lower, upper = max(lo, v - step), min(hi, v + step)
        result[j] = [lower, upper] if lower <= upper else None
    return result


class OfflinePlan:
    # Only pure geometry and preview methods. Never instantiate a Controller.
    cfg = runtime
    command = None
    busy = False
    revision = 0
    gate = threading.RLock()
    MAX_WAYPOINTS = core.Controller.MAX_WAYPOINTS
    _waypoints = core.Controller._waypoints
    _chain = core.Controller._chain
    _resolve = staticmethod(core.Controller._resolve)
    _start_base = core.Controller._start_base
    _waypoint_of = staticmethod(core.Controller._waypoint_of)


def gate(q):
    return waiting(dict(t=100, observed_at=100, moving=False, readback_deg=q))


def chains(q, names):
    test = OfflinePlan()
    test.pose = list(q)
    test.observed_at = time.time()  # simulated clock for a preview only
    request = [poses[n] for n in names]
    preview = core.Controller.plan_trajectory(test, request)
    base = test._start_base(q)[0]
    resolved = test._resolve(base, request)
    assert preview["poses"] == resolved
    for mode, origin in (("preview", q), ("controller", base)):
        points = test._chain(origin, resolved, set(preview["stops"]))[0]
        if mode == "preview":
            assert len(points) == preview["segments"]
        yield mode, points


def audit(q, points):
    prev = q
    out = []
    for i, end in enumerate(points, 1):
        size = max(abs(a-b) for a, b in zip(prev, end))
        invalid = [j for j, v in enumerate(end, 1)
                   if not cfg["course_limits_deg"][j][0] <= v <= cfg["course_limits_deg"][j][1]]
        minima = [math.inf] * 4
        n = max(1, math.ceil(size * 4))
        for k in range(n+1):
            p = [a+(b-a)*k/n for a, b in zip(prev, end)]
            c = checks.pose_check(world, p[:5], gripper.delta_for_j6(p[5]))
            margins = [safe_arm.workspace.clearance(p, keep), c.platform_mesh, c.table, c.arm_body]
            assert all(math.isfinite(v) for v in margins)
            minima = [min(x, y*1000) for x,y in zip(minima, margins)]
        out.append(dict(segment=i, step_deg=size, over_static_step=size > step,
                        outside_course=" ".join(f"J{j}" for j in invalid),
                        intervals=n, **dict(zip(fields, [round(v, 4) for v in minima]))))
        prev = end
    return out


fields = ["keepout_mm", "platform_mesh_mm", "fingers_table_mm", "links_table_mm"]
def check_simulation(q, names, expected):
    """Check against the actual controller with an in-memory arm, never a hardware backend."""
    import tempfile
    from unittest.mock import patch

    class Recorder(core.SimArm):
        def write6(self, pose, duration_ms):
            self.recorded.append(list(pose))
            super().write6(pose, duration_ms)

    with tempfile.TemporaryDirectory() as tmp:
        arm = Recorder()
        arm.recorded = []
        arm.pose = list(q)
        controller = core.Controller(tmp, arm=arm, hardware=False)
        assert controller.arm is arm and not controller.hardware
        assert controller.cfg["motion"]["max_step_deg"] == runtime["motion"]["max_step_deg"]
        projected = controller.plan_trajectory([poses[n] for n in names])
        assert projected["segments"] == len(next(chains(q,names))[1])
        with patch("core.time.sleep"):
            controller.trajectory("offline", [poses[n] for n in names])
        assert arm.recorded == expected
        return len(arm.recorded)


def main(q):
    summary = dict(start=q, static_step_deg=step, gate=gate(q),
                   default_speed_deg_s=speed_range[2], runtime_step_deg=runtime["motion"]["max_step_deg"],
                   course_first_step=intervals(q, cfg["course_limits_deg"]),
                   soft_first_step=intervals(q, cfg["soft_limits_deg"]), routes={})
    assert not summary["gate"]
    assert summary["course_first_step"][3] is None
    for j in range(1, 7):
        lo, hi = cfg["course_limits_deg"][j]
        allowed = [v for v in range(lo, hi+1) if abs(v-q[j-1]) <= step]
        assert (None if not allowed else [min(allowed), max(allowed)]) == summary["course_first_step"][j]
    # Synthetic boundary checks, never motion targets.
    for x, expected in [(-7, False), (-6, False), (-5, True), (-4, True)]:
        sample = list(q)
        sample[2] = x
        assert (intervals(sample, cfg["course_limits_deg"])[3] is not None) == expected
    rows = []
    for label, via in (("direct", []), ("observe", ["observe_v1"]), ("upright", ["upright"])):
        for mode, points in chains(q, via+["gesture_view"]):
            key = label+"_"+mode
            data = audit(q, points)
            minimum = {f: min(r[f] for r in data) for f in fields}
            result = dict(segments=len(points), samples=1+sum(r["intervals"] for r in data),
                          first_step_deg=data[0]["step_deg"], max_step_deg=max(r["step_deg"] for r in data),
                          outside_course_segments=sum(bool(r["outside_course"]) for r in data),
                          minimum=minimum, simulated_final_gate=gate(points[-1]))
            result["reject"] = (result["max_step_deg"] > step or result["outside_course_segments"] > 0
                                or min(minimum.values()) <= 0)
            if mode == "controller":
                result["sim_confirmed_segments"] = check_simulation(q, via+["gesture_view"], points)
            summary["routes"][key] = result
            rows.extend(dict(route=key, **r) for r in data)
    assert all(x["reject"] for x in summary["routes"].values())
    grid = []
    for speed in range(math.ceil(speed_range[0]), math.floor(speed_range[1])+1):
        machine = OfflinePlan()
        machine.cfg = dict(runtime,motion=motion_policy.motion_for(speed,cfg["motion"]))
        origin=machine._start_base(q)[0]
        for label,via in (("direct", []), ("observe", ["observe_v1"]), ("upright", ["upright"])):
            points=machine._resolve(origin,[poses[n] for n in via+["gesture_view"]])
            nominal=machine.cfg["motion"]["max_step_deg"]
            chain=machine._chain(origin,points,set())[0]
            first=max(abs(x-y) for x,y in zip(q,chain[0]))
            assert all(p[5] == q[5] for p in chain)
            grid.append(dict(speed_deg_s=speed,route=label,nominal_deg=round(nominal,3),
                             first_deg=first,over_nominal=first>nominal+1e-9,over_static=first>step,
                             j6_outside=not cfg["course_limits_deg"][6][0]<=chain[0][5]<=cfg["course_limits_deg"][6][1]))
    assert "Arm_Lib" not in sys.modules
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out/"speed-grid.csv").open("w",encoding="utf8",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(grid[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(grid)
    with (args.out/"segments.csv").open("w",encoding="utf8",newline="") as f:
        writer=csv.DictWriter(f, fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (args.out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf8",newline="\n")
    for name,r in summary["routes"].items():
        print(name, r["segments"],r["first_step_deg"],r["minimum"],r["reject"])


if __name__ == "__main__":
    main(actual)
