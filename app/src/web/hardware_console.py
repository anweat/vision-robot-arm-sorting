"""Manual-control adapter over the /api/v1 hardware service (docs/current/54).

The new bench used to need `--console http://127.0.0.1:8765` for every manual command. With only
`--hardware` the hardware service already owns the arm, the lease and the motion checks, so this
adapter maps the old ``Console`` calls onto ``motion/state``, ``motion/lease``, ``motion/run``,
``motion/stop`` and ``motion/signal``.

Planning is not reimplemented here: named poses, joint limits, segmentation, the cartesian IK
and the stick-driving step come from the same modules the old console and the board use
(``config/arm_limits.json``, ``teleop/motion_policy.py``, ``spatial/dofbot_kinematics.py``).
Every submitted move still passes the hardware service's own checks: lease, fresh readback,
start pose, joint limits (including the measured J5 range), readback per segment and resistance.
Only the standard library is used on this side.
"""
from __future__ import annotations

import math
import sys
import threading
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "src", ROOT / "src" / "teleop", ROOT / "src" / "adapters", ROOT / "src" / "spatial"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from hardware.client import RemoteError  # noqa: E402
import safe_arm  # noqa: E402
import motion_policy  # noqa: E402

GRIPPER_ACTIONS = ("grip", "open", "wide")
SPEED_MIN_DEG_S = 3.0      # only a fallback: the real range comes from config/arm_limits.json
SPEED_MAX_DEG_S = 40.0

_base_cfg = None
_runtime_cfg = None


def _configs():
    """arm_limits.json and the runtime view core.Controller builds from it (same numbers)."""
    global _base_cfg, _runtime_cfg
    if _base_cfg is None or _runtime_cfg is None:
        base = safe_arm.load_config(safe_arm.DEFAULT_CONFIG)
        cfg = motion_policy.runtime_config(base)
        # hardware/motion.py narrows J5 to the range this arm has been checked in (records 2026-12-03);
        # planning on the host must refuse the same numbers, the service checks them again anyway.
        try:
            from params import compute
            lo, hi = compute.j5_verified()
            for key in ("soft_limits_deg", "course_limits_deg"):
                was = cfg[key][5]
                cfg[key][5] = (max(float(lo), was[0]), min(float(hi), was[1]))
        except Exception:
            pass
        _base_cfg, _runtime_cfg = base, cfg
    return _base_cfg, _runtime_cfg


def _valid_pose(pose) -> bool:
    return (isinstance(pose, (list, tuple)) and len(pose) == 6
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose))


class HardwareConsoleError(ValueError):
    """A coded error from the hardware service, carrying the same message the board sent."""

    def __init__(self, code: str, message: str):
        super().__init__(f"硬件服务 {code}：{message}")
        self.code = code


class HardwareMotionError(ValueError):
    """A multi-step cartesian move failed part-way; the page gets the same counters as before."""

    def __init__(self, message: str, steps_done: int = 0, steps_total: int = 0):
        super().__init__(message)
        self.steps_done = steps_done
        self.steps_total = steps_total


class HardwareConsole:
    """The subset of ``serve.Console`` the manual page uses, backed by hardware Client."""

    CARTESIAN_STEPS = (5.0, 3.0, 2.0, 1.0, 0.5)  # core.cartesian allows 0-5 cm
    CARTESIAN_DEADBAND_CM = 0.25
    MAX_MOVES = 60
    DRIVE_TIMEOUT_S = 0.3                         # same as core.DRIVE_TIMEOUT_S
    RUN_TIMEOUT_S = 180.0

    def __init__(self, client, owner: str = "web"):
        self.client = client
        self.owner = owner
        base, _ = _configs()
        lo, hi, default = motion_policy.speed_range(base["motion"])
        self._speed_min, self._speed_max, self._speed_default = float(lo), float(hi), float(default)
        self._speed = float(default)
        self._lock = threading.Lock()
        self._signal = dict(led=None, beep=None)
        self._drive_cmd = None
        self._driving = False
        self._drive_reason = ""
        self._drive_mode = None
        self._stops = 0                               # how often stop() was asked
        self._since: int | None = None                # _stops when the running command began (begin())

    @property
    def target(self) -> str:
        return str(getattr(self.client, "url", self.client))

    # ---- errors and requests ---------------------------------------------------------------------------
    @staticmethod
    def _error(exc: RemoteError) -> "HardwareConsoleError":
        return HardwareConsoleError(exc.code, exc.message)

    def _json(self, path: str, body=None, timeout: float = 30.0):
        try:
            return self.client.json(path, body, timeout=timeout)
        except RemoteError as exc:
            raise self._error(exc) from exc

    def _speed_now(self) -> float:
        with self._lock:
            return self._speed

    def _lease(self, action: str) -> dict:
        return self._json("motion/lease", dict(owner=self.owner, action=action), timeout=5.0)

    def _run(self, body: dict, timeout_s: float | None = None) -> dict:
        """One submitted motion job, including the wait for its result (never sent twice)."""
        timeout_s = self.RUN_TIMEOUT_S if timeout_s is None else timeout_s
        payload = {k: v for k, v in dict(body, request_id=uuid.uuid4().hex, owner=self.owner).items()
                   if v is not None}
        end = time.monotonic() + timeout_s
        result, sent, last = None, False, None
        while time.monotonic() < end:
            try:
                if not sent:
                    result = self._json("motion/run", payload, timeout=10.0)
                    sent = True
                if result.get("dry") or result.get("state") != "running":
                    break
                result = self._json(f"motion/run/{result['id']}?wait_s=5", None, timeout=15.0)
            except HardwareConsoleError as exc:
                if exc.code != "offline":
                    raise
                last = exc
                time.sleep(0.3)
        if result is None:
            raise last or HardwareConsoleError("offline", "没有收到硬件服务对动作的应答")
        if not result.get("dry") and result.get("state") == "running":
            raise HardwareConsoleError("failed", f"{timeout_s:g} s 内动作没有结束")
        if not result.get("dry") and result.get("state") != "done":
            err = result.get("error") or {}
            raise HardwareConsoleError(err.get("code") or "failed",
                                       err.get("message") or f"动作未完成（{result.get('state')}）")
        return result

    # ---- state ----------------------------------------------------------------------------------------
    def status(self) -> dict:
        """The hardware state in the shape State.arm() and the page already read from Console."""
        raw = self._json("motion/state", timeout=5.0)
        base, cfg = _configs()
        pose = raw.get("readback_deg")
        command = raw.get("command_deg")
        grip = raw.get("grip") or {}
        lease = raw.get("lease")
        fk, clearance = None, None
        if _valid_pose(pose):
            try:
                fk = safe_arm.workspace.kin.forward(pose)
                clearance = safe_arm.workspace.clearance(pose, safe_arm.workspace.load_keep_out(base)) * 100.0
            except Exception:
                fk, clearance = None, None
        speed = self._speed_now()
        motion = motion_policy.motion_for(speed, base["motion"])
        with self._lock:
            signal = {k: v for k, v in self._signal.items()}
            driving, drive_mode, drive_reason = self._driving, self._drive_mode, self._drive_reason
        return dict(
            # A hardware service is one backend (real board or its built-in fake arm); it has no old
            # console /sim page, so the page must use the real/mesh view with the readback we give it.
            mode="hardware",
            pose=list(pose) if isinstance(pose, (list, tuple)) else [None] * 6,
            target=command, command=command,
            observed_at=raw.get("observed_at") or 0,
            grip=grip, gripper=base.get("gripper"),
            armed=bool(lease), owner=lease,
            busy=bool(raw.get("moving")) or bool(raw.get("run")),
            error=raw.get("error") or "", revision=None,
            fk=fk, clearance_cm=clearance,
            limits={str(k): list(v) for k, v in cfg["soft_limits_deg"].items()},
            speed=dict(value=speed, min=self._speed_min, max=self._speed_max, default=self._speed_default,
                       step_deg=motion["max_step_deg"], segment_ms=motion["segment_ms"],
                       settle_ms=motion["settle_ms"]),
            drive=dict(active=driving, mode=drive_mode, reason=drive_reason),
            signal=signal,
        )

    # ---- lease and simple commands --------------------------------------------------------------------
    def enable(self) -> dict:
        return self._lease("claim")

    def begin(self) -> None:
        """Start of a page motion command: take the lease before anyone renews it, and remember the stops so far,
        so a stop during the command's checks and planning also ends it."""
        with self._lock:
            self._since = self._stops
        self._lease("claim")

    def _stops_at_start(self) -> int:
        with self._lock:
            since, self._since = self._since, None
            return self._stops if since is None else since

    def _move(self, body: dict, since: int) -> dict:
        """Claim and run, unless stop() was asked since `since`: every claim would undo a stop between two steps.
        Checked on both sides of the claim -- a stop after the second check drops the lease and the run is refused."""
        def check():
            with self._lock:
                if self._stops != since:
                    raise HardwareConsoleError("stopped", "已按停止，后面的步骤不再执行")
        check()
        self._lease("claim")
        check()
        return self._run(body)

    def takeover(self) -> dict:
        return self._lease("takeover")

    def heartbeat(self) -> dict:
        return self._lease("beat")

    def stop(self) -> dict:
        with self._lock:
            self._stops += 1
            self._drive_cmd = None
            if self._driving:
                self._drive_reason = "已停止"
        return self._json("motion/stop", {}, timeout=3.0)

    def speed(self, value) -> dict:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError("速度必须是数字（°/s）")
        if not self._speed_min <= value <= self._speed_max:
            raise ValueError(f"速度只允许 {self._speed_min:g}–{self._speed_max:g} °/s")
        with self._lock:
            self._speed = float(value)
        return self.status()

    def led(self, colour) -> dict:
        return self.request("/api/led", dict(colour=colour))

    def beep(self, ms=120) -> dict:
        return self.request("/api/beep", dict(ms=ms))

    def request(self, path: str, body: dict | None = None, retry: bool = True) -> dict:
        """Old-page compatibility for the two signal paths (the Handler still posts /api/led & /api/beep)."""
        body = body or {}
        if path == "/api/led":
            reply = self._json("motion/signal", dict(led=body.get("colour"), beep_ms=None), timeout=5.0)
        elif path == "/api/beep":
            reply = self._json("motion/signal", dict(led=None, beep_ms=body.get("ms", 120)), timeout=5.0)
        else:
            raise ValueError(f"硬件手动适配器没有旧控制台接口 {path}")
        with self._lock:
            for key in ("led", "beep"):
                if reply.get(key) is not None:
                    self._signal[key] = reply[key]
        return reply

    def world(self) -> dict:
        raise ValueError("硬件服务没有仿真世界接口（/api/sim/world）")

    # ---- planning and moves ---------------------------------------------------------------------------
    def _cfg_for_speed(self, speed: float) -> dict:
        base, cfg = _configs()
        out = dict(cfg)
        out["motion"] = motion_policy.motion_for(speed, base["motion"])
        return out

    def _goto_waypoint(self, pose, named):
        _, cfg = _configs()
        if named is not None:
            if not isinstance(named, str):
                raise ValueError("命名位必须是字符串")
            poses = {k: v for k, v in (cfg.get("named_poses") or {}).items() if not k.startswith("_")}
            if named not in poses:
                raise ValueError(f"没有命名位 {named}")
            target = poses[named]
        else:
            target = pose
        if not isinstance(target, (list, tuple)) or len(target) not in (5, 6):
            raise ValueError("目标姿态必须是 5 或 6 个角度（null 表示不动）")
        out = []
        for v in target:
            if v is not None and (isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)):
                raise ValueError("目标姿态必须是 5 或 6 个角度（null 表示不动）")
            out.append(None if v is None else int(round(v)))
        return out + [None] * (6 - len(out))

    def goto(self, pose=None, named=None, dry=False) -> dict:
        waypoint = self._goto_waypoint(pose, named)
        if dry:
            result = self._run(dict(waypoints_deg=[waypoint], dry=True), timeout_s=15.0)
            count = int(result.get("segments") or 0)
            # keep the old Console.goto(dry=True) shape: Handler/Console.set_joints take len(plan['segments'])
            return dict(result, target=waypoint, segments=list(range(count)), segment_count=count)
        return self._move(dict(waypoints_deg=[waypoint], speed_deg_s=self._speed_now()), self._stops_at_start())

    def set_joints(self, targets, pose) -> int:
        if not isinstance(targets, (list, tuple)) or len(targets) != 6 or \
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in targets):
            raise ValueError("joints_deg 应为 6 个角度")
        if not _valid_pose(pose):
            raise ValueError("硬件服务还没有六轴回读，无法下发角度")
        target = [int(round(t)) for t in targets]
        if all(abs(t - p) < 1 for t, p in zip(target, pose)):
            return 0
        plan = self.goto(pose=target, dry=True)
        self.goto(pose=target)
        return len(plan.get("segments") or [])

    def gripper(self, action: str) -> dict:
        if action not in GRIPPER_ACTIONS:
            raise ValueError("夹爪动作只允许 wide / open / grip")
        self._move(dict(gripper=action), self._stops_at_start())
        return self.status()

    @staticmethod
    def _chunks(total: float, steps: tuple, deadband: float) -> list[float]:
        out: list[float] = []
        while abs(total) >= deadband:
            step = next((s for s in steps if s <= abs(total) + 1e-9), None)
            if step is None:             # a remainder between the deadband and the smallest step: that step, once
                out.append(steps[-1] if total > 0 else -steps[-1])
                break
            signed = step if total > 0 else -step
            out.append(signed)
            total = round(total - signed, 3)
        return out

    def _base_of(self, status: dict) -> list[int]:
        """Same base rule as core.Controller._start_base, from the hardware state we were given."""
        pose = status.get("pose")
        if not _valid_pose(pose):
            raise ValueError("关节回读不完整，不能做坐标移动")
        base, _ = _configs()
        tol = float(base["motion"].get("readback_tolerance_deg", 4))
        current = [min(float(c), top) for c, top in zip(pose, safe_arm.WRITE_MAX)]
        command = status.get("command")
        if not _valid_pose(command):
            return [int(round(v)) for v in current]
        arm_synced = all(abs(c - r) <= tol for c, r in zip(command[:5], current[:5]))
        out = [command[i] if arm_synced else current[i] for i in range(5)]
        grip = status.get("grip") or {}
        held = bool(grip.get("action") == "grip" and grip.get("holding")
                    and command[5] == grip.get("command")
                    and abs(command[5] - current[5]) > tol)
        out.append(command[5] if (abs(command[5] - current[5]) <= tol or held) else current[5])
        return [int(round(v)) for v in out]

    def move_to(self, target_cm, status: dict) -> int:
        """A cartesian target -> the same axis-by-axis 0.5-5 cm steps, planned on this host.

        /api/v1 has no single cartesian endpoint, so the old Console's /api/cartesian steps become
        motion/run waypoints; the hardware service still checks every segment and its J5 limit.
        """
        if not isinstance(target_cm, (list, tuple)) or len(target_cm) != 3 or \
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in target_cm):
            raise ValueError("target_cm 应为 [x, y, z] 厘米")
        tip = (status.get("fk") or {}).get("tip")
        if not tip or len(tip) < 3:
            # The Handler passes the status it just read; fall back to a fresh one if a caller did not.
            status = self.status()
            tip = (status.get("fk") or {}).get("tip")
        if not tip or len(tip) < 3:
            raise ValueError("硬件服务没有回读末端位置，无法做坐标移动")
        moves = [(axis, amount) for axis, want, now in zip("xyz", target_cm, tip)
                 for amount in self._chunks(round(want - now * 100.0, 2),
                                             self.CARTESIAN_STEPS, self.CARTESIAN_DEADBAND_CM)]
        if len(moves) > self.MAX_MOVES:
            raise ValueError(f"这一步要拆 {len(moves)} 个直角点动，超过 {self.MAX_MOVES} 步上限")
        done, since = 0, self._stops_at_start()
        try:
            for axis, amount in moves:
                base = self._base_of(self.status())
                speed = self._speed_now()
                goals = motion_policy.cartesian_goal(base, axis, amount, self._cfg_for_speed(speed))
                goal = goals[-1]
                self._move(dict(waypoints_deg=[[goal[0], goal[1], goal[2], goal[3], None, None]],
                                speed_deg_s=self._speed_now()), since)
                done += 1
        except ValueError as exc:
            raise HardwareMotionError(f"{exc}（已走 {done}/{len(moves)} 步，机械臂可能停在中间姿态）",
                                      steps_done=done, steps_total=len(moves)) from exc
        return done

    # ---- stick driving (same loop shape as core.Controller.drive, one motion/run per short step) --------
    def drive(self, mode, v, wrist=0) -> dict:
        """Latest stick deflection. A thread turns it into short motion/run steps and stops when stale.

        The hardware service has no drive endpoint; this keeps the old semantics at the gateway:
        each update claims/extends the lease, all-zero or no update for DRIVE_TIMEOUT_S ends it.
        """
        if mode not in ("cartesian", "joint"):
            raise ValueError("mode 只允许 cartesian / joint")
        if not isinstance(v, list) or len(v) != 4 or \
                any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x)
                    or not -1 <= x <= 1 for x in list(v) + [wrist]):
            raise ValueError("v 须为 4 个 −1..1 的数，wrist 为 −1..1")
        self._lease("claim")
        moving = any(abs(float(x)) > 1e-3 for x in v) or abs(float(wrist)) > 1e-3
        with self._lock:
            self._drive_cmd = dict(mode=mode, v=[float(x) for x in v], wrist=float(wrist), at=time.monotonic())
            start = not self._driving and moving
            if start:
                self._driving, self._drive_reason, self._drive_mode = True, "", mode
            active, drive_mode, reason = self._driving, self._drive_mode, self._drive_reason
        if start:
            threading.Thread(target=self._drive_loop, daemon=True, name="hardware-drive").start()
        return dict(drive=dict(active=active, mode=drive_mode, reason=reason))

    def _drive_loop(self) -> None:
        residual = [0.0] * 5
        try:
            while True:
                with self._lock:
                    cmd = self._drive_cmd
                    if (not cmd or time.monotonic() - cmd["at"] > self.DRIVE_TIMEOUT_S
                            or not (any(abs(x) > 1e-3 for x in cmd["v"]) or abs(cmd["wrist"]) > 1e-3)):
                        break
                    speed = self._speed
                dt = max(0.2, 1.0 / speed)
                try:
                    base = self._base_of(self.status())
                    goal = motion_policy.drive_goal(base, cmd["mode"], cmd["v"], cmd["wrist"], dt, speed,
                                                     residual, self._cfg_for_speed(speed))
                    if goal == base:
                        time.sleep(0.05)
                        continue
                    self._run(dict(waypoints_deg=[goal], speed_deg_s=speed))
                    with self._lock:
                        self._drive_reason = ""
                except HardwareConsoleError as exc:
                    with self._lock:
                        self._drive_reason = str(exc)
                    residual[:] = [0.0] * 5
                    if exc.code == "limit":        # a plan the arm could not follow now; try the next update
                        time.sleep(0.1)
                        continue
                    break
                except ValueError as exc:          # drive_goal could not solve this stick answer
                    with self._lock:
                        self._drive_reason = str(exc)
                    residual[:] = [0.0] * 5
                    time.sleep(0.1)
                except Exception as exc:            # noqa: BLE001
                    with self._lock:
                        self._drive_reason = str(exc)
                    break
        finally:
            with self._lock:
                self._driving = False
                self._drive_cmd = None
