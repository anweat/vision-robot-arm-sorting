"""The flow steps that are plain arm actions, not part of the grasp chain (capabilities.py groups
motion / interact / signal / flow): pose, gripper, speed, wait, wait_gesture, notify, and the ones the
board cannot do yet (led, buzzer, say, wait_voice), which refuse with what is missing.

Same shape as src/flow/steps.py: `fn(ctx, **params) -> Outcome`. Without `ctx.really` nothing moves (a dry
run answers "空跑"). Tests pass `ctx.backend` with the methods used here (goto / gripper / speed / interact).
Everything that really moves or lights up goes through the hardware service (src/hardware/client.py, doc 55
流4): `motion/run` for the named poses and joint angles, `motion/signal` for the LED and the buzzer.
"""
from __future__ import annotations

import json
import os
import time
import urllib.request
from pathlib import Path

from .capabilities import CAPABILITIES
from .steps import Context, Outcome, arm_backend, client

ROOT = Path(__file__).resolve().parents[2]
POLL_S = 0.3


class Unavailable(RuntimeError):
    pass


def named_pose(name: str) -> list:
    """[J1..J6] of config/arm_limits.json `named_poses`; null keeps that joint where it is."""
    poses = json.loads((ROOT / "config" / "arm_limits.json").read_text(encoding="utf-8")).get("named_poses") or {}
    if name not in poses:
        raise ValueError(f"没有命名位姿 {name!r}（有：{', '.join(k for k in poses if not k.startswith('_'))}）")
    return list(poses[name])


def _move(ctx: Context, target, what: str) -> Outcome:
    """One move of the plain actions: the caller's backend (`goto`), else `motion/run`."""
    backend, owned = arm_backend(ctx)
    if backend is not None and hasattr(backend, "goto"):
        if isinstance(target, str):
            backend.goto(named=target)
        else:
            backend.goto(pose=list(target))
        return Outcome("done", f"已到 {what}")
    if backend is None:
        return Outcome("done", f"空跑：未动（{what}）")
    try:
        backend.move(named_pose(target) if isinstance(target, str) else list(target))
    except Exception as exc:
        return Outcome("failed", f"到 {what} 失败：{exc}")
    finally:
        if owned:
            backend.close()
    return Outcome("done", f"已到 {what}")


def pose(ctx: Context, named: str = "observe_v1", **_) -> Outcome:
    return _move(ctx, named, named)


def joints(ctx: Context, pose=None, **_) -> Outcome:
    """Absolute joint angles (None keeps that joint): the whole path checked before it is sent (motion/run).
    A dance is a list of these."""
    return _move(ctx, list(pose), str(pose))


def _signal(ctx: Context, path: str, body: dict, what: str) -> Outcome:
    """LED and buzzer: `motion/signal` takes no lease and moves nothing."""
    backend = ctx.make_backend()
    if backend is not None and hasattr(backend, "signal"):
        backend.signal(path, body)
        return Outcome("done", what)
    if not ctx.really:
        return Outcome("done", f"空跑：{what}")
    try:
        client(ctx).signal(led=body.get("colour"), beep_ms=body.get("ms"))
    except Exception as exc:
        return Outcome("failed", f"{what}失败：{exc}")
    return Outcome("done", what)


COLOUR_TEXT = dict(off="灭灯", red="红灯", green="绿灯", blue="蓝灯", yellow="黄灯", white="白灯")


def led(ctx: Context, color: str = "green", **_) -> Outcome:
    return _signal(ctx, "/api/led", dict(colour=color), COLOUR_TEXT.get(color, color))


def buzzer(ctx: Context, ms: int = 120, **_) -> Outcome:
    return _signal(ctx, "/api/beep", dict(ms=int(ms)), f"蜂鸣 {int(ms)} ms")


def gripper(ctx: Context, action: str = "open", **_) -> Outcome:
    backend, owned = arm_backend(ctx)
    if backend is not None:
        try:
            backend.gripper(action, {"grip": 133, "open": 30, "wide": 11}.get(action, 30))
            result = backend.grip_result() if hasattr(backend, "grip_result") else None
        finally:
            if owned:
                backend.close()
    else:
        return Outcome("done", f"空跑：夹爪未动（{action}）")
    if action == "grip" and result == "not_closed":
        # 2026-12-03 实机：J6 锁死后连发 6 次合爪都停在 29°，这里却一直报「已合拢」，gripper_check 三轮全“通过”。
        return Outcome("failed", "夹爪没有合拢：舵机不响应（读回仍在张开位），先给机械臂断电重上电")
    if action == "grip" and result in ("holding", "empty"):
        return Outcome(result, "合爪：夹住" if result == "holding" else "合爪：空爪")
    return Outcome("done", {"open": "已张开", "grip": "已合拢", "wide": "已张到最大"}.get(action, action))


def speed(ctx: Context, value: float = 20, **_) -> Outcome:
    """The speed now travels with each action (`speed_deg_s` of motion/run), so there is no global setting
    left to change: the value is kept in the session and the execution steps send it with every move."""
    backend = ctx.make_backend()
    if backend is not None and hasattr(backend, "speed"):
        backend.speed(value)
        return Outcome("done", f"速度 {value}°/s")
    ctx.speed = float(value)
    ctx.sess.log("speed", value=float(value), what="execute 的每个动作按它发（speed_deg_s）")
    return Outcome("done", f"速度 {value}°/s（记在会话里，后面的动作按它发）")


def wait(ctx: Context, seconds: float = 2, **_) -> Outcome:
    end = time.time() + float(seconds)
    while time.time() < end:                    # a terminate() from the gateway ends the process meanwhile
        time.sleep(min(POLL_S, max(0.0, end - time.time())))
    return Outcome("done", f"等了 {seconds} s")


def _interact(ctx: Context) -> dict:
    """The recognitions, from the gateway that holds the voice/gesture rules (it starts the orchestrator with
    ARM_GATEWAY / ARM_GATEWAY_TOKEN). The hardware service has no gesture route yet (doc 55 语3), so a flow
    without a gateway cannot wait for one."""
    backend = ctx.make_backend()
    if backend is not None and hasattr(backend, "interact"):
        return backend.interact()
    gateway = os.environ.get("ARM_GATEWAY")
    if not gateway:
        raise Unavailable("等手势要走网关：没有 ARM_GATEWAY（硬件服务还没有手势接口，见 doc 55 语3）")
    req = urllib.request.Request(gateway.rstrip("/") + "/api/interact",
                                 headers={"X-Token": os.environ.get("ARM_GATEWAY_TOKEN", "")})
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def wait_gesture(ctx: Context, label: str = "ok", timeout_s: float = 60, **_) -> Outcome:
    """Wait for the recogniser to report `label` (the console's intents.py decides what counts: threshold,
    N frames in a row). Looks at /api/interact `recent` for a gesture newer than the start: accepted (it also
    ran the mapped command) or rejected (not armed, cooldown) both mean the hand was seen."""
    if not ctx.really and ctx.backend is None:
        return Outcome("matched", f"空跑：当作看到了 {label}")
    began = time.time()
    seen_ids: set = set()
    try:
        first = _interact(ctx)
        seen_ids = {r.get("id") for r in first.get("recent", [])}
    except Exception as exc:
        return Outcome("failed", f"读不到手势接口：{exc}")
    while time.time() - began < float(timeout_s):
        try:
            state = _interact(ctx)
        except Exception as exc:
            return Outcome("failed", f"读不到手势接口：{exc}")
        for r in state.get("recent", []):
            if r.get("id") in seen_ids:
                continue
            seen_ids.add(r.get("id"))
            if r.get("source") == "gesture" and r.get("input") == label:
                return Outcome("matched", f"看到手势 {label}（{r.get('status')}：{r.get('reason', '')}）")
        time.sleep(POLL_S)
    return Outcome("timeout", f"{timeout_s} s 内没看到手势 {label}")


def transcribe(ctx: Context, seconds: float = 3, **_) -> Outcome:
    if not ctx.really:
        return Outcome("done", "空跑，未录音")
    from hardware.client import RemoteError
    hw = client(ctx)
    try:
        result = hw.transcribe(hw.record(seconds)["wav"])
    except RemoteError as exc:
        return Outcome("unavailable" if exc.code == "unavailable" else "failed", str(exc))
    return Outcome("done", "转写完成", result)


def notify(ctx: Context, text: str = "", level: str = "info", **_) -> Outcome:
    return Outcome("done", str(text))


def _unavailable(name: str):
    def fn(ctx: Context, **_) -> Outcome:
        raise Unavailable(f"{CAPABILITIES[name]['label']}不可用：{CAPABILITIES[name]['needs']}")
    fn.__name__ = name
    return fn


STEPS = dict(transcribe=transcribe, pose=pose, joints=joints, gripper=gripper, speed=speed, wait=wait, wait_gesture=wait_gesture,
             notify=notify, led=led, buzzer=buzzer, say=_unavailable("say"), wait_voice=_unavailable("wait_voice"))
