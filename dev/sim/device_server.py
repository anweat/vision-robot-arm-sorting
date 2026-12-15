#!/usr/bin/env python3
"""The hardware service of doc 54 §3, running against the simulator (doc 55 仿1).

    python dev/sim/device_server.py --port 8770
    python app/src/hardware/client.py --url http://127.0.0.1:8770 info

It is not a second implementation of the protocol: it builds the same `hardware.server.Hardware` object and
`hardware.server.make_handler` that the board runs, and only swaps three parts — the arm (`world.WorldArm`), the
camera (rendered from the world, dev/sim/render.py) and the block model (ONNX). Anything the simulator does not
have (the `official` and `gesture` models, a microphone) answers `unavailable` by the same rule as the board.

The same port also answers the old console simulation's scene editing (`/api/sim/*`, `/api/bootstrap`,
`/api/sim/options`): a bench script lays the table out and reads the truth there, then executes through
`/api/v1`. One process, one world — not two simulations that drift apart.

Nothing here speaks for the real arm. The old console simulation (`sim_server.py`) is kept: the web page uses it.
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for sub in ("vision", "sim", "teleop", "tools", "interact"):
    sys.path.insert(0, str(ROOT / "dev" / sub))
    sys.path.insert(0, str(ROOT / "app" / "src" / sub))
sys.path.insert(0, str(ROOT / "app" / "src"))

import render as R           # noqa: E402
import world as W            # noqa: E402
from core import Controller   # noqa: E402  (app/src/teleop/core.py)
from hardware import camera as C, mic as MI, models as M, motion as MO, server as S   # noqa: E402


class RenderCamera(C.Camera):
    """The wrist camera, rendered from the arm's pose and the blocks on the table (dev/sim/render.py).

    The hardware camera publishes `(image, stamp)` and hands out a Frame; the console camera published JPEG
    bytes. This is the hardware side, so `hardware/server.py` can use it unchanged.
    """

    kind = "sim"

    def __init__(self, world: W.World, seed: int = 0):
        super().__init__()
        self.world = world
        self.renderer = R.Renderer(world.items, seed=seed)
        self.noise = np.random.default_rng(seed)
        self.map_revision = None
        self.view = None                    # (world revision, servos, clean frame, truth)
        self.thread = threading.Thread(target=self.run, daemon=True, name="camera")
        self.thread.start()

    def run(self) -> None:
        while not self.closed.is_set():
            try:
                with self.world.lock:
                    servos, blocks, revision = self.world.render_list()
                    laid = (self.world.map_revision, self.world.table, self.world.map_data)
                    solids, glass, decals = self.world.solids(), self.world.glass(), self.world.decals()
                if laid[0] != self.map_revision:
                    self.renderer.set_map(laid[1], laid[2])
                    self.map_revision = laid[0]
                if self.view is None or self.view[0] != revision:
                    frame, truth = self.renderer.render(servos, blocks, solids, glass, decals)
                    self.view = (revision, servos, frame, truth)
                else:
                    frame = self.view[2]
                self.publish(R.sensor(frame, self.noise), time.time())
            except Exception as exc:                        # noqa: BLE001  one bad frame must not stop the camera
                with self.cond:
                    self.error = f"仿真渲染失败：{exc}"
            self.closed.wait(0.05)

    def info(self) -> dict:
        return dict(super().info(), simulated=True)


class NoMic(MI.Mic):
    """The simulator's microphone: never looked for, never used, always `unavailable` (doc 55 仿1).

    `hardware.mic.Mic` probes the machine at start-up (`arecord -l`); on the board, or on any machine with a
    microphone, the simulator would then record the host's real sound and answer `200` instead of `unavailable`.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.device, self.name = None, "仿真没有麦克风"


def build(folder: Path, blocks: int = 4, seed: int = 0, map_name: str | None = W.DEFAULT_MAP.stem,
          bins: str | None = None, speed: float = 1.0, models=None, faults: dict | None = None):
    """(hardware, camera, control, closed): ready to serve; the caller closes camera and control."""
    world = W.World(seed, map_name)
    if bins:
        world.load_bins(bins)
    world.reset(blocks)
    if faults:                             # doc 55 仿3: the faults with their measured values
        world.set_faults(**faults)
    camera = RenderCamera(world, seed)
    control = Controller(folder, arm=W.WorldArm(world), hardware=False, camera=camera)
    control.time_scale = speed             # the simulated servos arrive at once; only the waiting is shortened
    closed = threading.Event()
    threading.Thread(target=S.poll, args=(control, closed), daemon=True).start()
    hw = S.Hardware(MO.Motion(control), camera, models or M.Models(), NoMic(), node="sim")
    return hw, camera, control, closed


def sim_routes(hw, world: W.World, control):
    """`hardware.server.make_handler` plus the simulator's scene editing, on the same port and the same world.

    `/api/sim/*` and `/api/bootstrap` are the old console simulation's (`dev/sim/sim_server.py`,
    app/src/teleop/server.py); here they exist so one process can be both: a bench script lays the table out and
    reads the truth through them, then executes through `/api/v1` -- the same blocks, not two simulations."""
    Base = S.make_handler(hw)

    class Handler(Base):
        def handle_safely(self, route) -> None:
            path = urlsplit(self.path).path
            if path == "/api/bootstrap" or path.startswith("/api/sim/"):
                try:
                    return self.scene(path)
                except Exception as exc:                    # noqa: BLE001  a bad request, not a broken server
                    return self.reply(dict(error=f"{type(exc).__name__}: {exc}"), status=409)
            return super().handle_safely(route)

        def scene(self, path: str) -> None:
            if path == "/api/bootstrap":
                return self.reply(dict(status=dict(mode="simulation", busy=control.busy), token="", node="sim"))
            if path == "/api/sim/world" and self.command == "GET":
                return self.reply(world.snapshot())
            if path == "/api/sim/options" and self.command == "GET":
                return self.reply(dict(maps=sorted(f.stem for f in W.CONFIG.glob("map_*.json")),
                                       bins=sorted(f.stem for f in W.CONFIG.glob("bins_*.json")),
                                       categories=list(W.CATEGORIES), speed=control.time_scale))
            if self.command != "POST":
                return self.reply(dict(error="只有 GET /api/sim/world、/api/sim/options"), status=404)
            n = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(n) or b"{}") if n else {}
            if control.busy:
                raise RuntimeError("机械臂动作中，不能改动场景")
            if path == "/api/sim/reset":
                world.reset(body.get("count", 4), body.get("seed"))
            elif path == "/api/sim/block":
                world.place(body.get("category"), body.get("map_cm"), body.get("yaw_deg", 0),
                            body.get("up", W.TOP), body.get("id"))
            elif path == "/api/sim/remove":
                world.remove(body.get("id"))
            elif path == "/api/sim/faults":
                world.set_faults(grip_miss=body.get("grip_miss"), servo_bias_deg=body.get("servo_bias_deg"),
                                 pose_jitter_deg=body.get("pose_jitter_deg"),
                                 stop_short_deg=body.get("stop_short_deg"))
            elif path == "/api/sim/map":
                world.set_map(body.get("name"))
            elif path == "/api/sim/prop":
                keys = ("yaw_deg", "name", "category", "colour", "inner_cm", "height_cm", "wall_cm", "size_cm")
                world.add_prop(body.get("kind"), body.get("map_cm"), **{k: body[k] for k in keys if k in body})
            elif path == "/api/sim/prop/remove":
                world.remove_prop(body.get("id"))
            elif path == "/api/sim/bins":
                world.load_bins(body.get("name"), **{k: body[k] for k in ("jitter_mm", "jitter_deg", "seed", "offsets",
                                                                        "only") if k in body})
            else:
                raise RuntimeError(f"未知操作 {path}")
            self.reply(world.snapshot())

    return Handler


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=8770, help="sim 组合默认地址（doc 54 §2）")
    p.add_argument("--blocks", type=int, default=4, help="blocks placed at random at start")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--speed", type=float, default=1.0, help="divide the per-segment waiting time (1 = as the real arm)")
    p.add_argument("--map", default=W.DEFAULT_MAP.stem, help="app/config/map_*.json name, or 'none' for a bare table")
    p.add_argument("--bins", help="app/config/bins_*.json name: stand its bins at their planned places")
    p.add_argument("--faults", choices=tuple(W.FAULT_PRESETS),
                   help="inject a fault with its measured values (doc 55 仿3): measured or base")
    p.add_argument("--output", type=Path)
    a = p.parse_args(argv)
    folder = a.output or ROOT / "data" / "sim" / ("device_" + time.strftime("%Y%m%d_%H%M%S"))
    faults = W.FAULT_PRESETS[a.faults] if a.faults else None
    hw, camera, control, closed = build(folder, a.blocks, a.seed, a.map, a.bins, a.speed, None, faults)
    server = S.Server(("127.0.0.1", a.port), sim_routes(hw, camera.world, control))
    print(f"device simulation: http://127.0.0.1:{a.port}/api/v1/info   session: {folder}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        closed.set()
        camera.close()
        control.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
