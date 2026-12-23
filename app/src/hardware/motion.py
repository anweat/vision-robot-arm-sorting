"""Motion as submit + query, over the console's Controller (src/teleop/core.py), which keeps every check it had:
joint limits, the 2 s control lease, short segments with readback, hold at the readback on resistance.

What this adds: a move is a job with an id. Submitting returns at once; the same request_id never moves the arm
twice, so a caller that lost the connection can ask again. The speed holds for that one move only, and the
readback correction (`settle`) runs here instead of over the network.
"""
from __future__ import annotations

import math
import sys
import threading
import time
from collections import OrderedDict
from pathlib import Path

from . import HardwareError

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))            # src, for params
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "teleop"))
import core  # noqa: E402
from params import compute  # noqa: E402

KEEP = 200
KINDS = ("waypoints_deg", "gripper", "j6_deg")
FIELDS = {"request_id", "owner", "start_deg", "start_tolerance_deg", "stops", "speed_deg_s", "settle", "preclose_deg",
          "readback_at_stops",
          "dry", "note", *KINDS}


def _number(v) -> bool:
    return not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)


def _as_error(exc: Exception) -> HardwareError:
    if isinstance(exc, HardwareError):
        return exc
    text = str(exc)
    code = ("limit" if isinstance(exc, core.PlanRejected) else "stalled" if isinstance(exc, core.Resisted) else
            "lease_lost" if isinstance(exc, core.LeaseLost) else "stale" if isinstance(exc, core.StaleCamera) else
            "bad_request" if isinstance(exc, (ValueError, TypeError)) else "failed")
    return HardwareError(code, text)


# What this arm reaches, where that is less than arm_limits.json allows: the site file's J5 range, the same
# number the planner flags its plans against (doc 55 参3). J5 sent to 182 stalls at 174
# (records/hardware-tests/2026-12-03-J5-range.json); the old console does not refuse it.
REACH = {5: compute.j5_verified()}


class Job:
    def __init__(self, ident: str, body: dict):
        self.id, self.body = ident, body
        self.state, self.error, self.stop_asked = "running", None, False
        self.reached: list = []
        self.settled: list = []
        self.grip = None
        self.timing: dict = {}
        self.done = threading.Event()

    def to_dict(self) -> dict:
        return dict(id=self.id, request_id=self.body["request_id"], state=self.state, reached_deg=self.reached,
                    settle=self.settled, grip=self.grip, error=self.error, timing=self.timing)


class Motion:
    def __init__(self, control: "core.Controller"):
        self.control = control
        for key in ("soft_limits_deg", "course_limits_deg"):
            for j, (lo, hi) in REACH.items():
                was = control.cfg[key][j]
                control.cfg[key][j] = (max(lo, was[0]), min(hi, was[1]))
        self.lock = threading.Lock()
        self.jobs: OrderedDict[str, Job] = OrderedDict()
        self.by_request: dict[str, Job] = {}
        self.current: Job | None = None
        self.count = 0

    # ---- read ------------------------------------------------------------------------------------------
    def info(self) -> dict:
        s = self.control.status()
        return dict(kind=s["mode"], limits_deg={str(k): list(v) for k, v in s["limits"].items()},
                    speed_deg_s={k: s["speed"][k] for k in ("min", "max", "default")}, lease_s=core.LEASE_S,
                    gripper={k: v for k, v in s["gripper"].items() if k.endswith("_deg")},
                    enforce=s["runtime"], config_sha256=self.control.config_hash[:12])

    def state(self) -> dict:
        s = self.control.status()
        job = self.current
        return dict(t=time.time(), readback_deg=s["pose"], observed_at=s["observed_at"], command_deg=s["command"],
                    moving=bool(s["busy"]), run=job.id if job and job.state == "running" else None,
                    lease=s["owner"], grip=s["grip"], error=s["error"] or None)

    # ---- lease -----------------------------------------------------------------------------------------
    def _held(self, owner) -> None:
        s = self.control.status()
        if s["owner"] == owner:
            return
        if s["owner"]:
            raise HardwareError("lease_held", f"{s['owner']} 正在控制", owner=s["owner"])
        raise HardwareError("lease_lost", "没有操作权或已过期；先 claim，并每 0.5 s beat 一次")

    def lease(self, owner, action: str) -> dict:
        if not isinstance(owner, str) or not 1 <= len(owner) <= 80:
            raise HardwareError("bad_request", "owner 必须是 1–80 个字符")
        if action == "claim":
            held = self.control.status()["owner"]
            if held not in (None, owner):
                raise HardwareError("lease_held", f"{held} 正在控制", owner=held)
            self.control.enable(owner)
        elif action == "beat":
            self.control.heartbeat(owner)
            self._held(owner)
        elif action == "takeover":
            self.stop()
            self.control.take_over(owner)
        elif action == "release":
            if self.control.status()["owner"] == owner:
                self.stop()
        else:
            raise HardwareError("bad_request", "action 只允许 claim / beat / release / takeover")
        return self.state()

    def stop(self) -> dict:
        """No segment after the one already sent; the gripper keeps its command. Anyone may call it."""
        job = self.current
        if job and job.state == "running":
            job.stop_asked = True
        self.control.stop()
        return self.state()

    def signal(self, led=None, beep_ms=None) -> dict:
        out = {}
        try:
            if led is not None:
                out["led"] = self.control.set_led(*((led, None) if isinstance(led, str) else (None, led)))
            if beep_ms is not None:
                out["beep"] = self.control.beep(beep_ms)
        except ValueError as exc:
            raise _as_error(exc) from exc
        return out

    # ---- precise readback and the touch probe (doc 55 流6) -----------------------------------------------
    def precise(self) -> dict:
        """Read-only: joint angles from the raw servo position, ~0.1° rather than whole degrees. Nothing moves."""
        try:
            return self.control.precise()
        except ValueError as exc:
            raise _as_error(exc) from exc

    def touch(self, body: dict) -> dict:
        """Lower the tip straight down until something holds it. **Moves the arm**; the caller must hold the lease."""
        allowed = {"owner", "max_cm", "step_mm", "stall_mm", "after", "lock_j2"}
        unknown = set(body) - allowed
        if unknown:
            raise HardwareError("bad_request", f"不认识的字段：{', '.join(sorted(unknown))}")
        for key in ("max_cm", "step_mm", "stall_mm"):
            if key in body and not _number(body[key]):
                raise HardwareError("bad_request", f"{key} 必须是数字")
        if "after" in body and (isinstance(body["after"], bool) or not isinstance(body["after"], int)):
            raise HardwareError("bad_request", "after 必须是整数")
        if not isinstance(body.get("lock_j2", False), bool):
            raise HardwareError("bad_request", "lock_j2 必须是 true/false")
        self._held(body.get("owner"))
        try:
            return self.control.touch(body["owner"], body.get("max_cm", 3.0), body.get("step_mm", 1.0),
                                      body.get("stall_mm", 3.0), body.get("after", 3), body.get("lock_j2", False))
        except Exception as exc:                                  # noqa: BLE001  carries the code the caller acts on
            raise _as_error(exc) from exc

    # ---- moves -----------------------------------------------------------------------------------------
    @staticmethod
    def _check(body: dict) -> None:
        unknown = set(body) - FIELDS
        if unknown:
            raise HardwareError("bad_request", f"不认识的字段：{', '.join(sorted(unknown))}")
        if not isinstance(body.get("request_id"), str) or not 1 <= len(body["request_id"]) <= 120:
            raise HardwareError("bad_request", "request_id 必须是 1–120 个字符")
        if sum(body.get(k) is not None for k in KINDS) != 1:
            raise HardwareError("bad_request", f"{' / '.join(KINDS)} 必须且只能给一个")
        if body.get("j6_deg") is not None and not _number(body["j6_deg"]):
            raise HardwareError("bad_request", "j6_deg 必须是数字")
        if not isinstance(body.get("readback_at_stops", False), bool) or \
                body.get("readback_at_stops") and body.get("waypoints_deg") is None:
            raise HardwareError("bad_request", "readback_at_stops 必须是 true/false，只用于 waypoints_deg")
        st = body.get("settle")
        if st is not None and (not isinstance(st, dict) or set(st) - {"threshold_deg", "extra_deg", "tries"}
                               or not all(_number(v) and v >= 0 for v in st.values())):
            raise HardwareError("bad_request", "settle 只接受非负数 threshold_deg / extra_deg / tries")
        if st and (st.get("extra_deg", 3) > 5 or st.get("tries", 2) > 3):
            raise HardwareError("bad_request", "settle 的 extra_deg 最大 5、tries 最大 3")

    def _check_start(self, body: dict) -> None:
        want = body.get("start_deg")
        if want is None:
            return
        tol = body.get("start_tolerance_deg", 3)
        if not isinstance(want, list) or len(want) not in (5, 6) or not all(v is None or _number(v) for v in want) \
                or not _number(tol):
            raise HardwareError("bad_request", "start_deg 必须是 5 或 6 个角度")
        now = self.control.status()["pose"]
        off = [abs(a - b) for a, b in zip(want, now) if a is not None and b is not None]
        if off and max(off) > tol:
            raise HardwareError("start_mismatch", f"当前姿态和起点差 {max(off):.0f}°（容差 {tol}°）", readback_deg=now)

    def submit(self, body: dict) -> dict:
        self._check(body)
        with self.lock:
            known = self.by_request.get(body["request_id"])
            if known:
                if known.body != body:
                    raise HardwareError("bad_request", "这个 request_id 已经用于另一个动作")
                return known.to_dict()
            if body.get("dry"):
                return self._dry(body)
            self._held(body.get("owner"))
            if self.current and self.current.state == "running" or self.control.status()["busy"]:
                raise HardwareError("busy", "上一个动作还没结束", run=self.current.id if self.current else None)
            self._check_start(body)
            self.count += 1
            job = Job(f"m-{self.count:04d}", body)
            self.jobs[job.id] = self.by_request[body["request_id"]] = self.current = job
            while len(self.jobs) > KEEP:
                _, old = self.jobs.popitem(last=False)
                self.by_request.pop(old.body["request_id"], None)
        threading.Thread(target=self._run, args=(job,), daemon=True, name=job.id).start()
        return job.to_dict()

    def query(self, ident: str, wait_s: float = 0) -> dict:
        job = self.jobs.get(ident) or self.by_request.get(ident)
        if job is None:
            raise HardwareError("not_found", f"没有动作 {ident}（只保留最近 {KEEP} 个）")
        job.done.wait(min(max(wait_s, 0), 30))
        return job.to_dict()

    def _targets(self, body: dict) -> list:
        return body["waypoints_deg"] if body.get("waypoints_deg") is not None else [[None] * 5 + [body["j6_deg"]]]

    def _dry(self, body: dict) -> dict:
        """The checks a move would get, with nothing sent."""
        if body.get("gripper") is not None:
            raise HardwareError("bad_request", "夹爪动作没有 dry；用 j6_deg")
        self._check_start(body)
        try:
            p = self.control.plan_trajectory(self._targets(body), body.get("stops"))
        except ValueError as exc:
            raise HardwareError("limit", str(exc)) from exc
        return dict(dry=True, poses_deg=p["poses"], segments=p["segments"], seconds=p["seconds"])

    def _run(self, job: Job) -> None:
        c, body, owner = self.control, job.body, job.body["owner"]
        began, before = time.perf_counter(), c.speed
        seg = dict(send_s=0.0, wait_s=0.0, readback_s=0.0, segments=0)

        def add(status: dict) -> dict:
            for s in (status.get("motion_timing") or {}).get("segments", []):
                seg["segments"] += 1
                for k in ("send_s", "wait_s", "readback_s"):
                    seg[k] += s[k]
            return status
        try:
            if body.get("speed_deg_s") is not None:
                c.set_speed(body["speed_deg_s"], owner)
            if body.get("gripper") is not None:
                s = add(c.gripper(owner, body["gripper"], preclose_deg=body.get("preclose_deg")))
                job.reached = [s["pose"]]
                job.grip = (s["grip"] or {}).get("result")
            else:
                s = add(c.trajectory(owner, self._targets(body), body.get("stops"),
                                     **(dict(readback_at_stops=True) if body.get("readback_at_stops") else {})))
                job.reached = [r if r is not None else s["pose"] for r in s["trajectory"]["reached"]]
                if body.get("settle") and body.get("waypoints_deg") is not None and s["trajectory"]["poses"]:
                    self._settle(job, s["trajectory"]["poses"][-1], add)
            job.state = "done"
        except Exception as exc:                                 # noqa: BLE001  the job carries the error
            err = _as_error(exc)
            job.state = "stopped" if job.stop_asked and err.code == "lease_lost" else "failed"
            job.error = err.to_dict()
            c.refresh()
            job.reached = job.reached or [c.status()["pose"]]
        finally:
            if body.get("speed_deg_s") is not None:
                c.set_speed(before, owner)
            job.timing = dict({k: round(v, 3) for k, v in seg.items()}, total_s=round(time.perf_counter() - began, 3))
            job.done.set()

    def _settle(self, job: Job, command: list, add) -> None:
        """Re-send J1-J5 joints that stopped short as command + (command - readback), as flow/stages._settle did."""
        st = dict(dict(threshold_deg=1.5, extra_deg=3, tries=2), **job.body["settle"])
        limits = self.control.status()["limits"]
        for _ in range(int(st["tries"])):
            rb = job.reached[-1]
            err = [c - r for c, r in zip(command[:5], rb[:5])]
            if max(abs(e) for e in err) < st["threshold_deg"]:
                return
            nxt = [c + max(-st["extra_deg"], min(st["extra_deg"], e)) if abs(e) >= st["threshold_deg"] else c
                   for c, e in zip(command[:5], err)]
            nxt = [int(round(min(max(v, limits[j][0]), limits[j][1]))) for j, v in enumerate(nxt, 1)]
            s = add(self.control.trajectory(job.body["owner"], [nxt + [None]]))
            job.reached[-1] = s["pose"]
            job.settled.append(dict(sent_deg=nxt, readback_deg=s["pose"]))
