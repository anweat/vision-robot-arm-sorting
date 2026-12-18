#!/usr/bin/env python3
"""Bring the host side up for one runtime combination (doc 55 流1; addresses from doc 54 §2).

    python app/scripts/host_up.py online     # ssh forward to the board, version check, module states
    python app/scripts/host_up.py board      # the board runs everything: check what answers here
    python app/scripts/host_up.py sim        # the /api/v1/ simulator (dev/sim/device_server.py)
    python app/scripts/host_up.py sim --url http://127.0.0.1:8772

It **moves nothing**: only `info` and `motion/state` are read. Three things get a plain sentence when they go
wrong: the board is not reachable, the local port is taken, and the two sides disagree on the version.
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "app"
sys.path.insert(0, str(APP / "src"))

from hardware import PROTOCOL   # noqa: E402
from hardware.client import Client, RemoteError   # noqa: E402

RUNTIME = APP / "config" / "runtime.json"
BOARD = os.environ.get("ARM_BOARD", "192.168.137.100")
LOCAL_PORT = 18766              # the forward 18766 -> board:8766


def combination(name: str) -> dict:
    try:
        combos = json.loads(RUNTIME.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SystemExit(f"读不到 {RUNTIME}：{exc}")
    if name not in combos:
        raise SystemExit(f"runtime.json 里没有组合 {name!r}；有：{', '.join(combos)}")
    return combos[name]


def host_port(url: str) -> tuple[str, int]:
    u = urlsplit(url)
    return u.hostname or "127.0.0.1", u.port or 80


def answering(host: str, port: int, timeout: float = 1.0) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def forward(board: str = BOARD, local: int = LOCAL_PORT, remote: int = 8766) -> tuple[bool, str]:
    """ssh -f -N -L local:127.0.0.1:remote root@board; returns (ok, the message to show)."""
    cmd = ["ssh", "-f", "-N", "-o", "ExitOnForwardFailure=yes", "-o", "ConnectTimeout=6",
           "-L", f"{local}:127.0.0.1:{remote}", f"root@{board}"]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=40)
    except FileNotFoundError:
        return False, "本机没有 ssh 命令；装 OpenSSH 客户端，或直接用 --url 指向已经转发好的地址"
    except subprocess.TimeoutExpired:
        return False, f"ssh 连 {board} 超时：板卡不在线，或不在同一网段"
    if r.returncode == 0:
        return True, f"已建转发 127.0.0.1:{local} → {board}:{remote}"
    err = (r.stderr or "").strip()
    low = err.lower()
    if "address already in use" in low:
        return False, f"本地端口 {local} 已被占用（可能已经转发过）；先查 netstat -ano | findstr {local}"
    if any(k in low for k in ("timed out", "no route", "unreachable", "refused")):
        return False, f"板卡 {board} 连不上：检查网线、IP，或板卡有没有开机"
    if "permission denied" in low:
        return False, f"板卡 {board} 拒绝登录：检查 SSH 密钥"
    return False, f"ssh 失败：{err[:200] or '没有输出'}"


def version_note(info: dict) -> str:
    """One sentence when the two sides disagree (protocol or commit), empty when they agree."""
    problems = []
    if info.get("protocol") != PROTOCOL:
        problems.append(f"协议本地 {PROTOCOL} ≠ 远端 {info.get('protocol')!r}")
    local = (APP / "VERSION").read_text(encoding="utf-8").strip() if (APP / "VERSION").exists() else None
    remote = info.get("commit")
    if local and remote and local != remote:
        problems.append(f"提交号本地 {local} ≠ 远端 {remote}")
    return "版本不一致：" + "；".join(problems) + "。先部署同一版本再动臂" if problems else ""


def describe(info: dict, state: dict) -> list[str]:
    m, c, mic = info.get("motion", {}), info.get("camera", {}), info.get("mic", {})
    lines = [
        f"节点 {info.get('node')}，协议 {info.get('protocol')}，提交号 {info.get('commit')}",
        f"OpenCV {info.get('opencv')}，numpy {info.get('numpy')}",
        f"运动：{m.get('kind')}，J5 限位 {m.get('limits_deg', {}).get('5')}，"
        f"速度 {m.get('speed_deg_s', {}).get('min')}–{m.get('speed_deg_s', {}).get('max')} °/s",
        f"相机：{c.get('kind')}，{c.get('size')}，序号 {c.get('seq')}" + ("（仿真）" if c.get("simulated") else ""),
    ]
    models = info.get("models") or []
    lines.append("模型：" + ("，".join(f"{x['name']} {x.get('state')}" for x in models) or "无"))
    lines.append(f"麦克风：{'可用 ' + str(mic.get('device')) if mic.get('available') else '不可用（' + str(mic.get('name') or '无') + '）'}")
    lines.append(f"回读 {state.get('readback_deg')}，在动 {state.get('moving')}，操作权 {state.get('lease')}")
    return lines


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("combo", nargs="?", default="online", choices=("online", "board", "sim"))
    p.add_argument("--board", default=BOARD, help="板卡 IP（online 组合建转发用）")
    p.add_argument("--url", help="覆盖组合里的运动/相机地址")
    a = p.parse_args(argv)
    combo = combination(a.combo)
    url = a.url or combo["motion"]
    host, port = host_port(url)
    print(f"组合 {a.combo}：motion/camera → {url}，mic {combo['mic']}，speech {combo['speech']}", flush=True)

    if a.combo == "online" and not answering(host, port):
        ok, msg = forward(a.board, port, 8766)
        print(("  " if ok else "！") + msg)
        if not ok:
            return 1
        time.sleep(0.6)

    hw = Client(url)
    try:
        info = hw.info()
    except RemoteError as exc:
        if exc.code == "offline":
            print(f"！连不上 {url}：{exc.message}")
            if a.combo == "sim":
                print("  仿真服务这样起：python dev/sim/device_server.py --port 8770"
                      "（或 dev/sim/start_local.sh DEVICE=1）")
            elif a.combo == "board":
                print("  这条组合是板卡本机跑；电脑上跑请用 online，或在板卡上跑")
            return 1
        print(f"！{exc}")
        return 1

    note = version_note(info)
    if note:
        print("！" + note)
    try:
        state = hw.state()
    except RemoteError as exc:
        print(f"！读到 info 但读不到运动状态：{exc}")
        return 1
    for line in describe(info, state):
        print("  " + line)
    print("不动臂：只读了 info 和 motion/state")
    return 1 if note else 0


if __name__ == "__main__":
    raise SystemExit(main())
