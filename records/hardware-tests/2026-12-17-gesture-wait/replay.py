"""Replay archived scores and readbacks with no network, controller, or camera."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "app/src"))
from flow import actions
from interact.gesture_wait import Reader
from interact.intents import load_config

rules = load_config()["gesture"]
cases = json.loads((HERE / "input.json").read_text())
assert len({row["sha256"] for row in cases}) == 40


class Playback:
    def __init__(self, rows):
        self.rows = iter(rows)
        self.t = 100
        self.seq = 0
        self.pose = actions.named_pose("gesture_view")[:4] + [92, 30]

    def state(self):
        return dict(t=self.t, observed_at=self.t, readback_deg=self.pose, moving=False, run=None, error=None)

    def detect(self, model, after):
        assert model == "gesture" and after == self.t
        row = next(self.rows)
        self.t += .2
        self.seq += 1
        return dict(stamp=self.t - .1, seq=self.seq, results=[row])


for threshold in (.6, .9):
    print("threshold", threshold, "background candidates",
          sum(r["truth"] == "none" and r["conf"] >= threshold for r in cases),
          "correct hand candidates",
          sum(r["truth"] == r["label"] and r["conf"] >= threshold for r in cases))
out = []
for row in cases:
    hw = Playback([row])
    if row["truth"] == "none":
        assert row["readback"]
        hw.pose = row["readback"]
    else:
        assert row["readback"] is None
    seen = Reader(hw).read()
    qualified = bool(seen and seen["conf"] >= rules["threshold"])
    out.append(dict(source=row["source"], simulated_pose=row["readback"] is None, calls=hw.seq,
                    qualified=qualified, correct=qualified and row["truth"] == row["label"]))

assert sum(x["calls"] for x in out if not x["simulated_pose"]) == 0
print("recorded background poses: 0/20 requested classification")
print("simulated waiting pose:", sum(x["correct"] for x in out), "/20 correct and above threshold")
for label in rules["labels"]:
    # Synthetic sequence of separate sampled frames, not a live timing measurement.
    group = [r for r in cases if r["truth"] == label]
    hw = Playback(group)
    ctx = SimpleNamespace(really=True, hw=hw)
    with patch.object(actions, "time") as clock:
        clock.monotonic.side_effect = lambda: clock.sleep.call_count
        result = actions.wait_gesture(ctx, label, timeout_s=len(group))
    if result.result == "failed" and hw.seq == len(group):
        raise AssertionError("unexpected read past the end")
    print(label, result.result, hw.seq)
print(json.dumps(out, indent=1))
