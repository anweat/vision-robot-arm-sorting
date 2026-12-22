# -*- coding: utf-8 -*-
"""Sample raw gesture detections through the hardware service while the arm is at gesture_view.

No motion: only reads /api/v1/motion/state and calls the gesture model. The gateway is not involved,
so nothing can be armed or executed; potential trigger runs are computed only for the report.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, "/root/arm-app/src")
from hardware.client import Client  # noqa: E402
from interact.gesture_wait import Reader, waiting  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=float, default=15.0)
parser.add_argument("--out", default="/tmp/gesture-sample.jsonl")
parser.add_argument("--hardware", default="http://127.0.0.1:8766")
args = parser.parse_args()

hw = Client(args.hardware)
state = hw.state()
start_state = {k: state.get(k) for k in ("t", "readback_deg", "observed_at", "moving", "run", "command_deg", "error")}
start_state["waiting"] = bool(waiting(state))
print("start", json.dumps(start_state, ensure_ascii=False), flush=True)
if not start_state["waiting"]:
    raise SystemExit("not at gesture_view; no detection requested")
reader = Reader(hw)
rows = []
attempts = 0
none_count = 0
t0 = time.monotonic()
with open(args.out, "w", encoding="utf-8") as f:
    while time.monotonic() - t0 < args.seconds:
        began = time.monotonic()
        attempts += 1
        try:
            row = reader.read()
        except Exception as exc:
            f.write(json.dumps(dict(kind="error", t=round(time.monotonic() - t0, 3), error=str(exc)), ensure_ascii=False) + "\n")
            print("error", type(exc).__name__, str(exc), flush=True)
            break
        item = dict(kind="row" if row else "none", t=round(time.monotonic() - t0, 3))
        if row:
            item.update(label=row.get("label"), conf=row.get("conf"))
            rows.append(item)
        else:
            none_count += 1
        f.write(json.dumps(item, ensure_ascii=False) + "\n")
        time.sleep(max(0.0, 1 / 6.0 - (time.monotonic() - began)))
state2 = hw.state()
end_state = {k: state2.get(k) for k in ("t", "readback_deg", "observed_at", "moving", "run", "command_deg", "error")}
end_state["waiting"] = bool(waiting(state2))
# Compute potential gateway runs (threshold 0.6, 3 consecutive frames of the same label).
cfg = json.loads(Path("/root/arm-app/config/interaction.json").read_text(encoding="utf-8"))["gesture"]
threshold, need = cfg["threshold"], cfg["frames"]
streak_label, streak_n, potential = None, 0, []
for row in rows:
    if row["conf"] < threshold:
        streak_label, streak_n = None, 0
        continue
    if row["label"] == streak_label:
        streak_n += 1
    else:
        streak_label, streak_n = row["label"], 1
    if streak_n >= need:
        potential.append(dict(label=row["label"], t=row["t"], conf=row["conf"], mapped=cfg["map"].get(row["label"])))
        streak_label, streak_n = None, 0
summary = dict(seconds=args.seconds, attempts=attempts, rows=len(rows), none=none_count,
               threshold=threshold, frames=need,
               high_conf=[r for r in rows if r["conf"] >= threshold],
               max_conf=max((r["conf"] for r in rows), default=None),
               potential_triggers=potential, start=start_state, end=end_state, out=args.out)
print("summary", json.dumps(summary, ensure_ascii=False), flush=True)
