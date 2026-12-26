"""Run a plan on the arm through the hardware service (docs/current/54, doc 55 流3).

Moved from `flow/stages.py`: `execute`, the dry-run and hardware backends, the continuous run and the set-down
correction. What the move changed:

  * the board does the readback correction: every move carries `settle={threshold_deg, extra_deg, tries}` and
    `motion/run` re-sends the joints that stopped short, so the flow no longer works corrections out from the
    readbacks itself (`stages._settle`);
  * a continuous run is one submission (`waypoints_deg` with `stops`), not a segment-by-segment trajectory;
  * the speed goes with each action (`speed_deg_s`); nothing sets a global speed any more;
  * a lost connection is not the flow's business: `Arm.run` asks again with the same `request_id`, which the
    board never runs twice. This module never retries a move on its own.

`stages.py` no longer keeps a copy (流4): `DryRun`, `Console`, `_settle`, its `execute`, `_run_continuous` and
`_correct_held` are gone, and `OBSERVE` / `settle_settings` now come from `flow/constants.py`.
"""

from __future__ import annotations

import math
import time
from typing import Callable, Sequence

from . import moves as MV
from .session import FlowSession, load_json
from .constants import OBSERVE, settle_settings
from .timing import stage

import solve                                        # noqa: E402  (also puts app/src on sys.path)
from planning.collision_map import CollisionMap     # noqa: E402
from hardware.client import Client, RemoteError     # noqa: E402

OWNER = "flow-execute"
SPEED_DEG_S = 20.0                 # °/s for a move without a policy of its own (arm_limits.json speed_default_deg_s)
EXTRA_MAX_DEG, TRIES_MAX = 5.0, 3  # what motion/run accepts in `settle` (hardware/motion.py)


class DryRun:
    """Pretends: the readback is the command. For checking a plan file end to end without an arm.
    `tracking(previous5, command5) -> reached5` stands in for servos that stop short; `settle` is then applied
    here the way motion/run does it on the board. Returns the same records as `Hardware`."""
    name = "dry-run"

    def __init__(self, start6: Sequence[float], tracking: Callable | None = None):
        self.pose = [float(v) for v in start6]
        self.tracking = tracking
        self.motion_timings = []
        self._grip = None

    def readback(self) -> list:
        return list(self.pose)

    def max_speed_deg_s(self) -> float:
        return SPEED_DEG_S

    def _go(self, cmd5) -> None:
        cmd5 = [float(v) for v in cmd5]
        self.pose[:5] = self.tracking(self.pose[:5], cmd5) if self.tracking else cmd5

    def _settle(self, cmd5, st: dict | None) -> list:
        """motion/run's settle: command + (command - readback), capped, up to `tries` times."""
        if not st:
            return []
        st = dict(dict(threshold_deg=1.5, extra_deg=3, tries=2), **st)
        out = []
        for _ in range(int(st["tries"])):
            err = [c - r for c, r in zip(cmd5[:5], self.pose[:5])]
            if max(abs(e) for e in err) < st["threshold_deg"]:
                break
            nxt = [c + max(-st["extra_deg"], min(st["extra_deg"], e)) if abs(e) >= st["threshold_deg"] else c
                   for c, e in zip(cmd5[:5], err)]
            self._go(nxt)
            out.append(dict(sent_deg=[round(v, 1) for v in nxt], readback_deg=list(self.pose)))
        return out

    def move(self, cmd5, speed_deg_s=None, settle: dict | None = None, readback_at_stops: bool = False) -> dict:
        self._go(cmd5)
        return dict(reached=[list(self.pose)], settle=self._settle(cmd5, settle), grip=self._grip, timing={})

    def gripper(self, action: str | None, j6: float, preclose_j6=None, speed_deg_s=None) -> str:
        j6 = float(j6)
        if action == "grip":
            self.pose[5] = j6
            self._grip = "holding"
        elif action in ("wide", "open"):
            self.pose[5] = j6
            self._grip = "release"
        else:
            self.pose[5] = j6
        return f"preclose {preclose_j6}, grip" if preclose_j6 is not None else str(action or f"jog J6 to {round(j6)}")

    def trajectory(self, waypoints, stops=(), speed_deg_s=None, settle: dict | None = None) -> dict:
        out = []
        for w in waypoints:
            if any(v is not None for v in w[:5]):
                self._go([self.pose[j] if v is None else v for j, v in enumerate(w[:5])])
            if w[5] is not None:
                self.pose[5] = float(w[5])
            out.append(list(self.pose))
        last = [self.pose[j] if v is None else v for j, v in enumerate(waypoints[-1][:5])] if len(waypoints) else []
        return dict(reached=out, settle=self._settle(last, settle) if last else [], grip=self._grip, timing={})

    def grip_result(self) -> str | None:
        return self._grip

    def close(self) -> None:
        pass


class Hardware:
    """The arm through the hardware service: `Arm.move` (motion/run) for every action, the readback correction
    and the speed done for that one action on the board. Replaces `stages.Console`."""
    name = "hardware"
    ACTIONS = ("wide", "open", "grip")

    def __init__(self, url: str | None = None, owner: str = OWNER, client: Client | None = None):
        self.client = client or Client(url)
        self.arm = self.client.control(owner)
        self.arm.__enter__()                  # the lease; `close` gives it back
        self._grip = None
        self._info = None
        self.motion_timings: list = []

    def readback(self) -> list:
        return [float(v) for v in self.client.state()["readback_deg"]]

    def max_speed_deg_s(self) -> float:
        if self._info is None:
            self._info = self.client.info()
        return float((self._info.get("motion") or self._info)["speed_deg_s"]["max"])

    def _run(self, body: dict) -> dict:
        """One submission. The same request is never sent twice from here: `Arm.run` does that itself."""
        r = self.arm.run(**{k: v for k, v in body.items() if v is not None})
        self.motion_timings.append(r.get("timing"))
        if body.get("gripper") is not None:
            self._grip = r.get("grip")
        return r

    def move(self, cmd5, speed_deg_s: float | None = None, settle: dict | None = None,
             readback_at_stops: bool = False) -> dict:
        """`cmd5`: J1-J5, or six angles when the gripper is to move along (a dance pose); None keeps a joint."""
        pose = list(cmd5)[:6]
        return self._run(dict(waypoints_deg=[pose + [None] * (6 - len(pose))], speed_deg_s=speed_deg_s, settle=settle,
                              readback_at_stops=readback_at_stops or None))

    def gripper(self, action: str | None, j6: float, preclose_j6=None, speed_deg_s: float | None = None) -> str:
        if action == "grip" and preclose_j6 is not None:
            self._run(dict(gripper=action, preclose_deg=int(preclose_j6), speed_deg_s=speed_deg_s))
            return f"preclose {preclose_j6}, grip"
        if action in self.ACTIONS:
            self._run(dict(gripper=action, speed_deg_s=speed_deg_s))
            return action
        self._run(dict(waypoints_deg=[[None] * 5 + [float(j6)]], speed_deg_s=speed_deg_s))
        return f"jog J6 to {round(j6)}"

    def trajectory(self, waypoints, stops=(), speed_deg_s: float | None = None, settle: dict | None = None) -> dict:
        """The whole run as one submission; the board stops at `stops` and settles at the end."""
        return self._run(dict(waypoints_deg=[list(w) for w in waypoints], stops=list(stops) or None,
                              speed_deg_s=speed_deg_s, settle=settle))

    def grip_result(self) -> str | None:
        return self._grip

    def close(self) -> None:
        try:
            self.arm.__exit__(None, None, None)
        except RemoteError:
            pass                      # the service is away; the lease lapses on its own (the beats stopped)


def _confirm_onsite(client: Client, confirm: Callable[[str], str] | None, what: str) -> None:
    """Ask before moving the real arm. A service that says it is the simulator needs no one on site."""
    info = client.info()
    if (info.get("motion") or info).get("kind") == "simulation":
        return
    ask = confirm or input
    answer = ask(f"{what} on the real arm ({client.url}). Is the area around the arm clear and someone on site? [yes/no] ")
    if str(answer).strip().lower() not in ("yes", "y", "是"):
        raise RuntimeError("not confirmed on site; nothing was sent")


def board_settle(st: dict) -> dict:
    """planning_tuning.json `execute` -> the `settle` of motion/run. The board settles J1-J5 itself."""
    extra, tries = float(st["extra_deg"]), int(st["tries"])
    if extra > EXTRA_MAX_DEG or tries > TRIES_MAX:
        raise ValueError(f"settle extra_deg <= {EXTRA_MAX_DEG:.0f} and tries <= {TRIES_MAX} (hardware/motion.py)")
    return dict(threshold_deg=float(st["settle_deg"]), extra_deg=extra, tries=tries)


def _speed_deg_s(policy: str, backend, slow_speed: float | None, given: float | None) -> float:
    """The °/s of one submission: `given`, else the policy's own (air: the board's maximum, slow: its setting)."""
    if given is not None:
        return float(given)
    if policy == "slow":
        return float(slow_speed)
    if policy == "air" and hasattr(backend, "max_speed_deg_s"):
        return float(backend.max_speed_deg_s())
    return SPEED_DEG_S


@stage("execute")
def execute(sess: FlowSession, plan_src=None, url: str | None = None, really: bool = False,
            confirm: Callable[[str], str] | None = None, backend=None, tolerance_deg: float = 4.0,
            start_tolerance_deg: float = 3.0, stop_after: int | None = None, settle: dict | bool | None = None,
            phases: Sequence[str] | None = None, grip_must_hold: bool = True, correct: bool | None = None,
            motion: str = "steps", speed_deg_s: float | None = None, owner: str = OWNER,
            client: Client | None = None) -> dict:
    """Run plan.json step by step and log each one to execution.jsonl.

    Without really=True (or with backend=DryRun) nothing moves. Before anything is sent: the plan must be ok
    with every step's checks ok, and the arm must stand at the plan's start (within start_tolerance_deg).
    Every move carries its speed and, unless `settle` is False, the board's readback correction (planning_tuning
    .json `execute`), then the readback is compared with the command; a grip must read 'holding'. Any miss stops
    the run where it is (no automatic recovery: back off with the hardware client).

    phases: run only the steps of these plan kinds (`pick`, `place`, `transit`), e.g. the grasp alone and the
    place later (docs/current/32 §2); the arm must then stand where the step before the first selected one ends.
    grip_must_hold=False: a grip that does not hold is recorded, not a stop (the check step judges it).
    correct: after a place's "lower" (and its settle), where the held block is by the readback is compared with
    where the plan puts it, and up to planning.correct.TRIES small moves take it there before the release, each
    only if it passes the planner's checks (solve/correct.py).
    motion: `steps` (each step its own move, stopped and checked) or `continuous` (the steps between a grip, a
    place's lower and the end go to the board as one submission, stopping only at gripper openings and the run's
    end; the settle and the checks above apply at the run's end: flow/moves.py, docs/current/42 §4).
    The returned dict carries the logged rows under `rows`."""
    p = load_json(plan_src) if plan_src is not None else sess.load("plan.json")
    if not p["ok"]:
        raise RuntimeError(f"the plan is not ok: {p.get('reasons', [])[:3]}")
    bad = [s["name"] for s in p["steps"] if not s["check"]["ok"]]
    if bad:
        raise RuntimeError(f"steps with failed checks: {bad}")
    for s in p["steps"]:
        pre = s.get("preclose_j6")
        if pre is not None and (s.get("kind") != "gripper" or s.get("action") != "grip"
                                or type(pre) is not int or not 0 <= pre < s["command"][5]):
            raise ValueError("preclose_j6 is only valid on a grip step below its final command")
    start = list(p["task"].get("start") or OBSERVE)
    chosen = [i for i, s in enumerate(p["steps"]) if phases is None or s["plan"] in phases]
    if not chosen:
        raise RuntimeError(f"the plan has no steps of {list(phases)}")
    if chosen[0] > 0:
        start = list(p["steps"][chosen[0] - 1]["command"][:5])
    settings = p.get("tuning", {}).get("values", {}).get("execute", {})
    if correct is None:
        # D4/HT04 的调参入口：`execute.correct`（布尔，默认 true）。仿真 bench 用
        # `--set execute.correct=false` 关掉，就能和开着修正跑同一条计划做对照（R07 的对照组）。
        raw = settings.get("correct", True)
        correct = bool(raw.get("enabled", True)) if isinstance(raw, dict) else bool(raw)
    groups = MV.runs(p["steps"], chosen, motion, correct)
    air = settings.get("air", {})
    slow = settings.get('slow_descend', {})
    slow_enabled = slow.get('enabled', False)
    slow_speed = slow.get('speed_deg_s', 8)
    if slow_enabled and (isinstance(slow_speed, bool) or not isinstance(slow_speed, (int, float)) or not 3 <= slow_speed <= 40):
        raise ValueError('slow_descend.speed_deg_s must be in 3..40')
    prefixes = air.get("step_prefixes", []) if air.get("enabled", False) else []
    if prefixes:
        if air.get("speed") != "max" or not isinstance(prefixes, list) or any(not isinstance(v, str) or not v for v in prefixes):
            raise ValueError("air policy needs step_prefixes and speed=max")
        groups = MV.policy_runs(p["steps"], chosen, motion, correct, prefixes)
    if slow_enabled:
        groups = MV.policy_runs(p['steps'], chosen, motion, correct, prefixes, slow=True)
    if backend is None:
        if not really:
            backend = DryRun(start + [float(p["task"].get("start_j6", 30))])
        else:
            client = client or Client(url)
            _confirm_onsite(client, confirm, f"execute {len(p['steps'])} steps")
            backend = Hardware(client=client, owner=owner)
    st = None if settle is False else board_settle(settle_settings(settle if isinstance(settle, dict) else None))
    log_name = "execution.jsonl"
    result = dict(backend=backend.name, steps=len(chosen), done=0, ok=False, stopped=None,
                  phases=list(phases) if phases else None, motion=motion)
    rows = []
    grip_rb = None
    try:
        rb = backend.readback()
        off = max(abs(a - b) for a, b in zip(rb[:5], start))
        if off > start_tolerance_deg:
            raise RuntimeError(f"the arm stands at {[round(v) for v in rb[:5]]}, the plan starts at {start} "
                               f"({off:.0f} deg off): plan again from here")
        sess.append(log_name, dict(event="start", backend=backend.name, readback=rb, plan=str(plan_src or "plan.json"),
                                   phases=result["phases"], motion=motion,
                                   runs=[[g[0], g[-1]] for g in groups if len(g) > 1]))
        n = 0
        for group in groups:
            if stop_after is not None and n >= stop_after:
                result["stopped"] = f"stop_after {stop_after}"
                break
            if stop_after is not None:
                group = group[:stop_after - n]
            policy = "air" if MV.is_air(p["steps"][group[0]], prefixes) else "precise"
            if slow_enabled and p['steps'][group[0]].get('name') == 'descend slow':
                policy = 'slow'
            speed = _speed_deg_s(policy, backend, slow_speed, speed_deg_s)
            if len(group) > 1:
                rows_g, rb = _run_continuous(backend, p, group, None if policy == "air" else st,
                                             correct, grip_rb, tolerance_deg, speed)
                for row in rows_g:
                    row["execution_policy"] = policy
                    row["speed_deg_s"] = speed
                    sess.append(log_name, row)
                    rows.append(row)
                bad = next((row for row in rows_g if "problem" in row), None)
                if bad is not None:
                    result["stopped"] = f"step {bad['i']} {bad['name']}: {bad['problem']}"
                    break
                n += len(group)
                result["done"] = n
                continue
            i = group[0]
            s = p["steps"][i]
            began = time.time()
            fix = fixes = resend = None
            if s["kind"] == "move":
                rec = backend.move(s["command"][:5], speed_deg_s=speed,
                                   settle=None if policy == "air" else st)
                sent = s["command"][:5]
                fixes = list(rec.get("settle") or [])
            else:
                kwargs = dict(preclose_j6=s["preclose_j6"]) if s.get("preclose_j6") is not None else {}
                j6_before = backend.readback()[5]
                sent = backend.gripper(s.get("action"), s["command"][5], speed_deg_s=speed, **kwargs)
                rec = dict(timing={})
                if s.get("action") == "grip":
                    # 2026-12-03 实机（两次）：合爪指令发下去了，但 J6 停在张开值不动（伺服偶发不响应，
                    # 与 11-25 的记录同源）。回读完全没动就重发一次 —— 只会重发同一条合爪命令，
                    # 不会掩盖“夹到异物的停住”（那种情况回读会变）。
                    j6_after = backend.readback()[5]
                    if j6_before is not None and j6_after is not None and abs(j6_after - j6_before) < 1.0:
                        time.sleep(0.15)
                        first_sent = sent
                        sent = backend.gripper(s.get("action"), s["command"][5], speed_deg_s=speed, **kwargs)
                        resend = dict(j6_before=j6_before, j6_after_first=j6_after, first_sent=first_sent,
                                      j6_after_resend=backend.readback()[5])
            rb = backend.readback()
            if correct and s["kind"] == "move" and s["plan"] == "place" and s["name"] == "lower":
                rb, fix = _correct_held(backend, p, s["command"], rb, grip_rb)
            if s.get("action") == "grip":
                grip_rb = rb              # where the pads really closed: the held block's model is rebuilt from it
            row = dict(event="step", i=i, plan=s["plan"], name=s["name"], kind=s["kind"], sent=sent,
                       command=s["command"], readback=rb, seconds=round(time.time() - began, 2),
                       execution_policy=policy, speed_deg_s=speed)
            if (rec.get("timing") or {}).get("total_s") is not None:
                row["timing"] = rec["timing"]
                row["seconds"] = rec["timing"]["total_s"]
            if s.get("preclose_j6") is not None:
                row["preclose_j6"] = s["preclose_j6"]
            if fixes:
                row["settle"] = fixes
            if fix is not None:
                row["correction"] = fix
            if resend is not None:
                row["grip_resend"] = resend
            if s["kind"] == "move" and not (fix and fix.get("nudges")):   # a nudged pose is off on purpose
                dev = max(abs(a - b) for a, b in zip(rb[:5], s["command"][:5]))
                row["deviation_deg"] = round(dev, 1)
                if dev > tolerance_deg:
                    row["problem"] = f"readback {dev:.0f} deg off the command"
            elif s.get("action") == "grip":
                g = backend.grip_result()
                row["grip_result"] = g
                if g not in ("holding", "dry-run") and grip_must_hold:
                    row["problem"] = f"grip reads {g!r}, not holding"
            sess.append(log_name, row)
            rows.append(row)
            if "problem" in row:
                result["stopped"] = f"step {i} {s['name']}: {row['problem']}"
                break
            n += 1
            result["done"] = n
        else:
            result["ok"] = result["stopped"] is None
    except Exception as exc:
        result["stopped"] = f"{type(exc).__name__}: {exc}"
        sess.append(log_name, dict(event="execution_fault", reason=result["stopped"], ok=False))
        sess.append(log_name, dict(event="end", **result))
        raise
    finally:
        backend.close()
    sess.append(log_name, dict(event="end", **result))
    sess.log("execute", **result)
    return dict(result, rows=rows)


def _run_continuous(backend, p: dict, group: Sequence[int], st: dict | None, correct: bool, grip_rb,
                    tolerance_deg: float, speed_deg_s: float | None = None) -> tuple[list[dict], list]:
    """One run of steps as one submission (flow/moves.py); the board settles at its end, then the set-down is
    corrected. Returns (rows, readback at the end)."""
    began = time.time()
    steps = [p["steps"][i] for i in group]
    stop_at = MV.stops(p["steps"], group)
    rec = backend.trajectory([MV.waypoint(s) for s in steps], stop_at, speed_deg_s=speed_deg_s, settle=st)
    reached = list(rec.get("reached") or [])
    fixes = list(rec.get("settle") or [])
    rb = backend.readback()
    last = steps[-1]
    fix = None
    if correct and last["kind"] == "move" and last["plan"] == "place" and last["name"] == "lower":
        rb, fix = _correct_held(backend, p, last["command"], rb, grip_rb)
    seconds = round(time.time() - began, 2)
    rows = []
    for k, (i, s) in enumerate(zip(group, steps)):
        final = k == len(group) - 1
        at = rb if final else (reached[k] if k < len(reached) else None)
        row = dict(event="step", i=i, plan=s["plan"], name=s["name"], kind=s["kind"], sent=MV.waypoint(s),
                   command=s["command"], readback=at, run=[group[0], group[-1]], stop=k in stop_at,
                   seconds=seconds if final else 0.0, timing_run=[group[0], group[-1]])
        if final:
            if (rec.get("timing") or {}).get("total_s") is not None:
                row["timing"] = rec["timing"]
            if fixes:
                row["settle"] = fixes
            if fix is not None:
                row["correction"] = fix
        if s["kind"] == "move" and at is not None and not (final and fix and fix.get("nudges")):
            dev = max(abs(a - b) for a, b in zip(at[:5], s["command"][:5]))
            row["deviation_deg"] = round(dev, 1)
            tol = tolerance_deg if (final or k in stop_at) else max(tolerance_deg, MV.PASS_TOLERANCE_DEG)
            if dev > tol:
                row["problem"] = f"readback {dev:.0f} deg off the command"
        rows.append(row)
    return rows, rb


def _correct_held(backend, p: dict, cmd, rb, grip_rb=None) -> tuple[list, dict]:
    """At a set-down pose: nudge until the held block is where the plan puts it by the readback (solve/correct.py),
    each move checked against the map first. Returns (readback, record). The nudge goes out as a plain move with
    a tight settle; the board does the readback correction, as for every other move."""
    from planning import correct as CR
    record = dict(first=None, nudges=[], applied=False, reason=None, held_model=None)
    tight = dict(threshold_deg=CR.SETTLE_DEG, extra_deg=board_settle(settle_settings())["extra_deg"],
                 tries=min(CR.SETTLE_TRIES, TRIES_MAX))
    try:
        cmap = CollisionMap.load(p["map"]["file"])
    except (KeyError, OSError, ValueError) as e:
        return rb, dict(applied=False, reason=f"no map to check a nudge against ({e})")
    for n in range(CR.TRIES + 1):
        r = solve.correct(p, cmap, cmd, rb, grip_rb, extra_deg=tight["extra_deg"])
        if r["error_mm"] is None:
            return rb, dict(applied=False, reason=r["reason"])
        record.update(first=record["first"] or r["error_mm"], held_model=r["held_model"], last_error_mm=r["error_mm"])
        if n == CR.TRIES:                       # only to see where the last nudge left it
            break
        if r["goal"] is None:
            record["reason"] = r["reason"]
            break
        rec = backend.move(r["goal"][:5], settle=dict(tight))
        rb = backend.readback()
        record["nudges"].append(dict(goal=[round(v, 2) for v in r["goal"]], moved_deg=r["moved_deg"],
                                     settle=list(rec.get("settle") or []), readback=rb))
        record["applied"] = True
    e0, e1 = record["first"], record["last_error_mm"]
    record["note"] = (f"held block {math.hypot(e0[0], e0[1]):.1f} mm / {e0[2]:+.1f} mm off at the readback -> "
                      f"{math.hypot(e1[0], e1[1]):.1f} mm / {e1[2]:+.1f} mm after {len(record['nudges'])} nudge(s)")
    return rb, record
