"""Summarize the post-reconnect new-set sessions (2026-12-22, board UTC evening).

Stdlib only. Run in this directory: python summarize_new.py
Reads sessions-new/*/located.json and execution.jsonl. Trial order is the order of execution.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
SESSIONS = HERE / "sessions-new"
OUT = HERE / "summary-new.json"

SCANS = [
    ("N0", "board2-new-184247", "initial new-setup scan before any grip"),
    ("NR1", "board2-new-after-r1-184549", "after right b1 trial 1"),
    ("NR2", "board2-new-after-r2-184722", "after right b1 trial 2"),
    ("NC1F", "board2-new-after-c1fail-184913", "after center trial 1 stalled, manual release, safe retreat and scan"),
    ("NC1", "board2-new-after-c1b-185059", "after center trial 1 retry succeeded"),
    ("NC2", "board2-new-after-c2-185220", "after center trial 2 succeeded"),
    ("NL1", "board2-new-after-l1-185346", "after left trial 1 succeeded"),
    ("NRE", "board2-new-after-reorient-185837", "after user turned left block, scan only"),
    ("NRE2", "board2-new-after-reorient2-190116", "after user turned left block again, scan only"),
    ("NRES", "board2-new-after-restore-190353", "after user tried to restore left block, scan only"),
    ("NGF", "board2-new-after-ghostfail-190557", "after empty grip on a ghost, safe retract, scan"),
    ("NF6", "board2-new-after-final6-191727", "after left trial 2 (sixth success)"),
]

# (trial id, object class to locate, pre-scan code, post-scan code, execution session, counted)
TRIALS = [
    ("right-1", "other", "N0", "NR1", "board2-new-184247", True),
    ("right-2", "other", "NR1", "NR2", "board2-new-after-r1-184549", True),
    ("center-1-attempt-stalled", "kitchen", "NR2", "NC1F", "board2-new-after-r2-184722", False),
    ("center-1", "kitchen", "NC1F", "NC1", "board2-new-after-c1fail-184913", True),
    ("center-2", "kitchen", "NC1", "NC2", "board2-new-after-c1b-185059", True),
    ("left-1", "hazardous", "NC2", "NL1", "board2-new-after-c2-185220", True),
    ("left-2-final6", "hazardous", "NGF", "NF6", "board2-new-after-ghostfail-190557", True),
]

# Touch calibration is constant in map_a4_v4.
TOUCH = dict(x_cm=0.07, y_cm=6.75, z_cm=-1.42, yaw_deg=-0.8,
             source="app/config/map_a4_v4.json placement.base_from_map; yaw not applied")


def load(p: Path):
    return json.loads(p.read_text(encoding="utf-8"))


def load_jsonl(p: Path):
    return [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]


def main():
    scans = {}
    for code, sid, note in SCANS:
        d = load(SESSIONS / sid / "located.json")
        r = d["registration"]
        b = r.get("bundle", {})
        scans[code] = dict(code=code, session=sid, note=note,
                           median_x_cm=r["map_origin_base_cm"][0], median_y_cm=r["map_origin_base_cm"][1],
                           median_yaw_deg=r.get("yaw_deg"),
                           bundle_x_cm=b.get("origin_cm", [None])[0], bundle_y_cm=b.get("origin_cm", [None, None])[1],
                           bundle_yaw_deg=b.get("yaw_deg"),
                           blocks=[dict(name=o["name"], cls=o.get("class"), centre_m=o["centre_m"], yaw_deg=o.get("yaw_deg"),
                                        views=o.get("views")) for o in d["objects"]])

    def get_obj(code, cls):
        # One/two-view weak detections are ghosts; confirmed blocks have >= 3 views.
        objs = [o for o in scans[code]["blocks"] if o["cls"] == cls and (o.get("views") or 0) >= 3]
        if len(objs) != 1:
            raise RuntimeError(f"{code}: expected one confirmed {cls} block, got {len(objs)}: {[(o['name'], o['cls']) for o in scans[code]['blocks']]}")
        return objs[0]

    trials = []
    for tid, cls, pre, post, ex_sid, counted in TRIALS:
        a, b = get_obj(pre, cls), get_obj(post, cls)
        dx = (b["centre_m"][0] - a["centre_m"][0]) * 100
        dy = (b["centre_m"][1] - a["centre_m"][1]) * 100
        ex = load_jsonl(SESSIONS / ex_sid / "execution.jsonl")
        ends = [r for r in ex if r.get("event") == "end"]
        end = ends[-1] if ends else {}
        grippers = [r for r in ex if r.get("event") == "step" and r.get("kind") == "gripper"]
        trials.append(dict(
            id=tid, cls=cls, pre=pre, post=post, execution_session=ex_sid, counted_in_ok6=counted,
            ok=end.get("ok"), done=end.get("done"), stopped=end.get("stopped"),
            grip=[dict(i=g.get("i"), name=g.get("name"), result=g.get("grip_result"), readback=g.get("readback"),
                       problem=g.get("problem")) for g in grippers],
            before_centre_m=a["centre_m"], after_centre_m=b["centre_m"],
            before_yaw_deg=a["yaw_deg"], after_yaw_deg=b["yaw_deg"],
            delta_x_cm=round(dx, 3), delta_y_cm=round(dy, 3), shift_cm=round(math.hypot(dx, dy), 3),
            direction_deg=round(math.degrees(math.atan2(dy, dx)), 2),
            delta_yaw_deg=round(b["yaw_deg"] - a["yaw_deg"], 2),
        ))

    ok6 = [t for t in trials if t["ok"] and t["counted_in_ok6"]]
    out = dict(date="2026-12-22 (evening board UTC, post-reboot new setup)",
               device="Atlas 200I DK A2 (davinci-mini)", app_base="63009a2", map="map_a4_v4",
               status="6 ok executions; not a clean fixed-map six-sample set; origin methods not yet selected",
               successful_ok_executions=len(ok6), touch_calibration=TOUCH,
               map_drift_note="Median registration moved from x=-1.44/yaw0.57 at N0 through -1.8..-2.0 during right/center/left1 to -0.51/yaw3.98 after user turned the left block, then about -0.08/yaw4.5 for NRES/NGF/NF6. The final (sixth) success ran on the shifted map registration.",
               position_note="Left trial 1 was at x=-10.73 cm; before the sixth trial the hazardous block had been moved by hand to x=-3.23 cm; sixth trial was run there with a deliberate place yaw 30 deg and avoid_j5=[254.5] so pick/place J5 stayed within 32-175. It is not a same-position repeat of left trial 1.",
               scans=[scans[c] for c, _, _ in SCANS], trials=trials,
               final_arm_readback_deg=[117, 105, 5, 1, 91, 110], hardware_service="stopped after this data set; gateway not started / not armed",
               caveats=[
                   "Six ok executions exist in the new set (right x2, center x2, left x2) but map registration drifted during manual block adjustments, especially before the sixth trial; not a valid fixed-map six-trial comparison for deciding the origin method yet.",
                   "Center trial 1 first attempt stalled at step lower (servo 6 expected 133 read 128) while holding; it was manually opened/retracted, rescanned, and a retry succeeded. The stalled attempt is recorded but not counted.",
                   "One center retry and final sixth are ok; the initial empty-grip ghost attempt at b4 and plan limits rejections are not counted.",
                   "After a reboot and manual re-layout the map origin moved from the earlier (pre-reboot) placement, so the earlier 3 successes were discarded per user instruction and are not mixed into this set.",
                   "Many single-view weak detections appear in raw located.json across scans; they were not treated as confirmed blocks. The final sixth plan used avoid_j5 because aligned candidates had J5 ~254 out of the verified 90-175 range.",
               ])
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("successful_ok_executions", len(ok6))
    for t in trials:
        print(t["id"], "ok", t["ok"], t["done"], "dx", t["delta_x_cm"], "dy", t["delta_y_cm"], "|d|", t["shift_cm"], "dyaw", t["delta_yaw_deg"])


if __name__ == "__main__":
    main()
