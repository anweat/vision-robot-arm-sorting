"""Read fresh gesture frames only while the wrist is stationary at gesture_view."""
import json
import math
from pathlib import Path

_LIMITS = json.loads((Path(__file__).resolve().parents[2] / "config/arm_limits.json").read_text("utf-8"))
_TARGET = _LIMITS["named_poses"]["gesture_view"]
_TOL = _LIMITS["motion"]["readback_tolerance_deg"]


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def waiting(state):
    """Use the board clock and its existing two-second readback freshness limit."""
    now, observed = state.get("t"), state.get("observed_at")
    pose = state.get("readback_deg")
    return (state.get("moving") is False and not state.get("run") and not state.get("error")
            and number(now) and number(observed) and 0 < observed <= now <= observed + 2
            and isinstance(pose, list) and len(pose) == len(_TARGET)
            and all(number(x) and (goal is None or abs(x - goal) <= _TOL)
                    for x, goal in zip(pose, _TARGET)))


class Reader:
    def __init__(self, hw):
        self.hw = hw
        self.seq = None

    def read(self):
        before = self.hw.state()
        if not waiting(before):
            return None
        result = self.hw.detect("gesture", after=before["t"])
        after = self.hw.state()
        stamp, seq = result.get("stamp"), result.get("seq")
        if not (waiting(after) and number(stamp) and before["t"] < stamp <= after["t"]
                and after["t"] - stamp <= 2 and type(seq) is int and seq > 0):
            return None
        if self.seq is not None and seq <= self.seq:
            return None
        self.seq = seq
        rows = result.get("results")
        if not isinstance(rows, list) or len(rows) != 1 or not isinstance(rows[0], dict):
            return None
        row = rows[0]
        conf = row.get("conf")
        if number(conf) and 0 <= conf <= 1 and isinstance(row.get("label"), str):
            return row
        return None
