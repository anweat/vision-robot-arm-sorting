"""Summarize the 2026-12-22 board2 trial session evidence (stdlib only).

Run from this record directory: python summarize.py
Reads sessions/*/located.json, task.json and execution.jsonl, and writes summary.json.
The trial ordering is fixed below because sessions are named by time, not by trial.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
SESSIONS = HERE / "sessions"
OUT = HERE / "summary.json"

# Scan order. S2 is after the failed b1 attempt and the safe retract, before the retry.
SCANS = [
    ("S0", "board2-live-180458", "initial scan before any grip"),
    ("S1", "board2-after-180745", "after b2 grip trial 1"),
    ("S2", "board2-afterfail-181342", "after b1 failed attempt, safe retract, then scan"),
    ("S3", "board2-after-b1-181525", "after b1 retry succeeded"),
    ("S4", "board2-after-b2second-181722", "after b2 grip trial 2; b1 second attempt failed after this scan"),
]

TRIALS = [
    dict(id="b2-1", object="b2", execute_session="board2-live-180458", before="S0", after="S1", ok=True,
         note="grip holding 129; 10/10 steps"),
    dict(id="b1-1-failed", object="b1", execute_session="board2-after-180745", before="S1", after="S2", ok=False,
         note="step 3 grip not_closed; J6 command 133 readback 29; retracted to safe pose"),
    dict(id="b1-1-retry-ok", object="b1", execute_session="board2-afterfail-181342", before="S2", after="S3", ok=True,
         note="grip holding 128; 10/10 steps"),
    dict(id="b2-2", object="b2", execute_session="board2-after-b1-181525", before="S3", after="S4", ok=True,
         note="grip holding 129; 10/10 steps"),
    dict(id="b1-2-failed", object="b1", execute_session="board2-after-b2second-181722", before="S4", after=None, ok=False,
         note="step 3 grip not_closed; J6 command 133 readback 29; retracted and hardware service stopped; no post-scan"),
]

TOUCH = dict(x_cm=0.07, y_cm=6.75, z_cm=-1.42, yaw_deg=-0.8,
             source="app/config/map_a4_v4.json placement.base_from_map; yaw not applied (carried from v2 touch calibration)")


def load_json(p: Path):
    return json.loads(p.read_text(encoding="utf-8"))


def obj(located: dict, name: str) -> dict:
    return next(o for o in located["objects"] if o.get("name") == name)


def scan_row(code: str, session: str, note: str) -> dict:
    d = load_json(SESSIONS / session / "located.json")
    r = d["registration"]
    b = r.get("bundle", {})
    return dict(
        code=code, session=session, note=note,
        date_note="2026-12-22 (board UTC; see command logs for timestamps)",
        views=r.get("views"), registration_yaw_deg=r.get("yaw_deg"),
        median=dict(x_cm=r["map_origin_base_cm"][0], y_cm=r["map_origin_base_cm"][1], yaw_deg=r.get("yaw_deg")),
        bundle=dict(x_cm=b.get("origin_cm", [None])[0], y_cm=b.get("origin_cm", [None, None])[1],
                    yaw_deg=b.get("yaw_deg")),
        touch=dict(x_cm=TOUCH["x_cm"], y_cm=TOUCH["y_cm"], yaw_deg=TOUCH["yaw_deg"]),
        blocks={n: dict(centre_m=obj(d, n)["centre_m"], yaw_deg=obj(d, n)["yaw_deg"], views=obj(d, n).get("views"))
                for n in ("b1", "b2")},
        located_objects=[o.get("name") for o in d["objects"]],
    )


def exec_info(session: str) -> dict:
    path = SESSIONS / session / "execution.jsonl"
    if not path.exists():
        return {}
    rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    end = next((r for r in reversed(rows) if r.get("event") == "end"), {})
    grips = [r for r in rows if r.get("event") == "step" and r.get("name") == "grip"]
    return dict(steps=end.get("steps"), done=end.get("done"), ok=end.get("ok"), stopped=end.get("stopped"),
                grip=[dict(result=g.get("grip_result"), readback=g.get("readback"), problem=g.get("problem"))
                      for g in grips])


def main():
    scans = [scan_row(*s) for s in SCANS]
    by_code = {s["code"]: s for s in scans}
    trials = []
    for t in TRIALS:
        before = obj(load_json(SESSIONS / t["execute_session"] / "located.json"), t["object"])
        # Before state uses the scan named in `before`, not necessarily the same raw session as execute_session.
        before = by_code[t["before"]]["blocks"][t["object"]]
        xs, ys = before["centre_m"], None
        info = exec_info(t["execute_session"])
        row = {k: t[k] for k in ("id", "object", "before", "after", "ok", "execute_session", "note")}
        row["execution"] = info
        if t["after"] is not None:
            after = by_code[t["after"]]["blocks"][t["object"]]
            dx = (after["centre_m"][0] - before["centre_m"][0]) * 100
            dy = (after["centre_m"][1] - before["centre_m"][1]) * 100
            row.update(before_centre_m=before["centre_m"], after_centre_m=after["centre_m"],
                       before_yaw_deg=before["yaw_deg"], after_yaw_deg=after["yaw_deg"],
                       delta_x_cm=round(dx, 3), delta_y_cm=round(dy, 3),
                       shift_cm=round(math.hypot(dx, dy), 3),
                       direction_deg=round(math.degrees(math.atan2(dy, dx)), 2),
                       delta_yaw_deg=round(after["yaw_deg"] - before["yaw_deg"], 2))
        trials.append(row)
    out = dict(
        date="2026-12-22", device="Atlas 200I DK A2 (davinci-mini)", app_base="63009a2", map="map_a4_v4",
        hardware_service="127.0.0.1:8766 (stopped at end of this partial attempt)", gateway="not started / not armed",
        status="incomplete", required_grips=6, successful_grips=sum(1 for t in trials if t["ok"]),
        origin_methods=["median (per-view median)", "bundle (joint view solve)", "touch calibration (map placement)"],
        touch_calibration=TOUCH, scans=scans, trials=trials,
        final_arm_readback_deg=[116, 105, 5, 2, 90, 29],
        caveats=[
            "Only b2 (2) and b1 (1) grips succeeded: 3/6; left/centre/right each twice not yet achieved.",
            "b1 attempts 1 and 2 failed at grip with not_closed; J6 readback stayed 29 after command 133.",
            "Air test at safe pose: open 30 -> grip 132 (empty) -> open 29, so J6 moved there; cause of b1 low-pose failure not determined.",
            "After scans also contain one/two-view weak block detections b3+; they are in raw located.json but not used as true blocks.",
            "Displacements are in base coordinates from located.json centre_m of each scan; each scan has its own registration. No origin method selected yet.",
        ],
    )
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {OUT.name}; successful_grips={out['successful_grips']}/{out['required_grips']}")
    for t in trials:
        if "shift_cm" in t:
            print(f"{t['id']}: {t['object']} dx={t['delta_x_cm']:+.3f} cm dy={t['delta_y_cm']:+.3f} cm "
                  f"|d|={t['shift_cm']:.3f} cm dyaw={t['delta_yaw_deg']:+.1f} deg ok={t['ok']}")
        else:
            print(f"{t['id']}: ok={t['ok']} (no after scan)")


if __name__ == "__main__":
    main()
