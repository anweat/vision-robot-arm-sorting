# -*- coding: utf-8 -*-
"""Offline check of a safe_arm recovery from the folded readback to gesture_view.

No device, no network, no Arm_Lib: uses safe_arm's own validate_target / plan_segments /
check_keep_out / run_segments with an in-memory arm, and planning's geometry for clearances.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--repo", type=Path, default=HERE.parents[2])
parser.add_argument("--out", type=Path, required=True)
args = parser.parse_args()
src = args.repo.resolve() / "app/src"
sys.path[:0] = [str(src), str(src / "teleop"), str(src / "adapters")]
import safe_arm  # noqa: E402
import planning  # noqa: E402
from planning import checks, gripper  # noqa: E402
from planning.collision_map import CollisionMap  # noqa: E402
from interact.gesture_wait import waiting  # noqa: E402

cfg = safe_arm.load_config(safe_arm.DEFAULT_CONFIG)
source = HERE.parent / "2026-12-22-gesture-recheck/recovered-joints.log"
readings = [json.loads(line)["pose"] for line in source.read_text("utf-8").splitlines() if line.startswith("{")]
assert len(readings) >= 2 and all(p == readings[0] for p in readings)
actual = list(readings[0])
target = [90, 60, 80, 40, 92, 0]   # gesture_view's first four axes; J5 kept; J6 returns to course minimum 0
safe_arm.validate_target(actual, target, cfg)
whole_margin = safe_arm.check_keep_out(actual, target, cfg, recover=False)
step = cfg["motion"]["max_step_deg"]
segments = safe_arm.plan_segments(actual, target, step)
world = planning.world(CollisionMap.empty())
keep = safe_arm.workspace.load_keep_out(cfg)
prev = list(actual)
rows = []
for i, seg in enumerate(segments, 1):
    safe_arm.validate_target(prev, seg, cfg)
    safe_arm.check_keep_out(prev, seg, cfg, recover=False)
    size = max(abs(a - b) for a, b in zip(prev, seg))
    minima = [math.inf] * 4
    n = max(1, math.ceil(size * 4))
    for k in range(n + 1):
        p = [a + (b - a) * k / n for a, b in zip(prev, seg)]
        c = checks.pose_check(world, p[:5], gripper.delta_for_j6(p[5]))
        margins = [safe_arm.workspace.clearance(p, keep), c.platform_mesh, c.table, c.arm_body]
        minima = [min(x, y * 1000) for x, y in zip(minima, margins)]
    outside = [j for j, v in enumerate(seg, 1)
               if not cfg["course_limits_deg"][j][0] <= v <= cfg["course_limits_deg"][j][1]]
    rows.append(dict(segment=i, step_deg=round(size, 4), outside_course=" ".join(f"J{j}" for j in outside),
                     keepout_mm=round(minima[0], 4), platform_mm=round(minima[1], 4),
                     fingers_table_mm=round(minima[2], 4), links_table_mm=round(minima[3], 4)))
    prev = list(seg)


class FakeArm:
    def __init__(self):
        self.pose = list(actual)
        self.commands = []

    def read(self):
        return list(self.pose)

    def write6(self, pose, duration_ms):
        self.pose = list(pose)
        self.commands.append(list(pose))


events = []
fake = FakeArm()
safe_arm.run_segments(fake, lambda event, **fields: events.append(dict(event=event, **fields)), segments,
                      cfg, cfg["motion"]["segment_ms"], [], start=actual)
gate = waiting(dict(t=100, observed_at=100, moving=False, readback_deg=segments[-1]))
summary = dict(actual=actual, target=target, max_step_deg=step, segment_count=len(segments),
               whole_path_keepout_margin_cm=round(whole_margin * 100, 3),
               first_segment=segments[0], final_segment=segments[-1],
               final_waiting_gate=bool(gate),
               max_segment_step_deg=max(r["step_deg"] for r in rows),
               outside_course_segments=[r["segment"] for r in rows if r["outside_course"]],
               minima={k: min(r[k] for r in rows) for k in
                       ("keepout_mm", "platform_mm", "fingers_table_mm", "links_table_mm")},
               sim_commands_sent=len(fake.commands),
               sim_segments_match=all(a == b for a, b in zip(fake.commands, segments)),
               sim_non_segment_events=[e["event"] for e in events if e["event"] != "segment"])
args.out.mkdir(parents=True, exist_ok=True)
with (args.out / "segments.csv").open("w", encoding="utf-8", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
(args.out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
(args.out / "segments.json").write_text(json.dumps(segments, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(json.dumps(summary, ensure_ascii=False, indent=2))
