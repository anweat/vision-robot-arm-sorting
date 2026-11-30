"""Local monotonic timings. Controller spans nest inside RPC spans: never add both."""
from __future__ import annotations

from functools import wraps
import time


def stage(phase):
    def decorate(fn):
        @wraps(fn)
        def measured(sess, *args, **kwargs):
            began, ok, result = time.perf_counter(), False, None
            try:
                result = fn(sess, *args, **kwargs)
                ok = not isinstance(result, dict) or result.get("ok", True)
                return result
            finally:
                details = result.get("timing", {}) if isinstance(result, dict) else {}
                sess.log("phase_timing", phase=phase, seconds=round(time.perf_counter() - began, 6),
                         ok=bool(ok), session=str(sess.path), details=details)
        return measured
    return decorate


class Meter:
    """Instrument a backend without changing its protocol. Missing controller telemetry stays unknown."""
    def __init__(self, backend):
        self.backend = backend
        self.reset()

    def __getattr__(self, name):
        return getattr(self.backend, name)

    def reset(self):
        self.began = time.perf_counter()
        self.calls = []

    def _call(self, method, *args, **kwargs):
        began = time.perf_counter()
        try:
            return getattr(self.backend, method)(*args, **kwargs)
        finally:
            self.calls.append(dict(method=method, seconds=time.perf_counter() - began))

    def move(self, cmd):
        return self._call("move", cmd)

    def gripper(self, action, j6, **kwargs):
        return self._call("gripper", action, j6, **kwargs)

    def trajectory(self, waypoints, stops):
        return self._call("trajectory", waypoints, stops)

    def readback(self):
        return self._call("readback")

    def grip_result(self):
        return self._call("grip_result")

    def finish(self, resend_count=0):
        total = time.perf_counter() - self.began
        read = sum(c["seconds"] for c in self.calls if c["method"] in ("readback", "grip_result"))
        commands = sum(c["seconds"] for c in self.calls if c["method"] not in ("readback", "grip_result"))
        reports = getattr(self.backend, "motion_timings", None)
        controller = list(reports or [])
        if reports is not None:
            reports.clear()
        return dict(total_s=round(total, 6), command_rpc_s=round(commands, 6),
                    readback_rpc_s=round(read, 6), other_s=round(max(0, total - commands - read), 6),
                    resend_count=resend_count, controller=controller or None,
                    segment_count=sum(len(c["segments"]) for c in controller) if controller else None,
                    speed_deg_s=sorted({s["speed_deg_s"] for c in controller for s in c["segments"]})
                    if controller else None)
