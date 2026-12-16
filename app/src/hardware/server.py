"""The hardware service (docs/current/54 §3). On the board, with the Ascend environment sourced:

    python src/hardware/server.py --hardware          # real servos, /dev/video0, NPU models, microphone
    python src/hardware/server.py                     # no hardware: a still picture and a simulated arm

Starting it moves nothing; only POST /api/v1/motion/run does. It listens on 127.0.0.1 only; another computer
comes through `ssh -N -L 18766:127.0.0.1:8766 root@<board>`.

    GET  /api/v1/info
    GET  /api/v1/motion/state            POST /api/v1/motion/{lease,run,stop,signal}
    GET  /api/v1/motion/run/<id>?wait_s=10
    GET  /api/v1/camera/frame?after=T                      image/jpeg, X-Frame-Time, X-Frame-Seq
    GET  /api/v1/models                                    which models are ready (blocks4, official, gesture)
    GET  /api/v1/models/<name>/detect?after=T&conf=0.25    JSON: results + the picture they were found in
    GET  /api/v1/models/<name>/image?after=T               image/jpeg with the boxes drawn (opens in a browser)
    POST /api/v1/models/<name>/detect                      the same on the picture in the request body
    POST /api/v1/mic/record {"seconds": 3}                 audio/wav
    POST /api/v1/mic/transcribe  audio/wav                 {text, seconds}
"""
from __future__ import annotations

import argparse
import base64
import json
import sys
import threading
import time
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

from hardware import HardwareError, PORT, PROTOCOL          # noqa: E402
from hardware.speech import MAX_WAV, Speech                  # noqa: E402
from hardware import camera as C, mic as MI, models as M, motion as MO   # noqa: E402

PREFIX = "/api/v1"
MAX_JSON, MAX_IMAGE = 64 * 1024, 8 * 1024 * 1024


class Hardware:
    def __init__(self, motion: MO.Motion, camera: C.Camera, models: M.Models, mic: MI.Mic, node: str = "board"):
        self.motion, self.camera, self.models, self.mic, self.node = motion, camera, models, mic, node
        self.speech = Speech()

    def info(self) -> dict:
        import cv2
        import numpy
        version = ROOT / "VERSION"
        return dict(node=self.node, protocol=PROTOCOL, commit=version.read_text().strip() if version.exists() else None,
                    t=time.time(), opencv=cv2.__version__, numpy=numpy.__version__, motion=self.motion.info(),
                    camera=self.camera.info(), models=self.models.info(), mic=self.mic.info())

    def detect(self, name: str, after=None, conf: float = M.CONF, jpeg: bytes | None = None) -> tuple[dict, bytes]:
        """(result, jpeg). The model sees the decoded JPEG that is returned, so anyone can repeat the result."""
        began = time.perf_counter()
        model = self.models.get(name)
        frame = None
        if jpeg is None:
            frame = self.camera.frame(after)
            jpeg = frame.jpeg
        got_s = time.perf_counter() - began
        image = M.decode(jpeg)
        found, infer_s = model.detect(image, conf)
        return dict(model=name, results=found, size=[image.shape[1], image.shape[0]],
                    stamp=frame.stamp if frame else None, seq=frame.seq if frame else None,
                    timing=dict(frame_s=round(got_s, 4), infer_s=infer_s,
                                total_s=round(time.perf_counter() - began, 4))), jpeg


def _float(q: dict, key: str, default=None):
    if key not in q:
        return default
    try:
        return float(q[key])
    except ValueError as exc:
        raise HardwareError("bad_request", f"{key} 必须是数字") from exc


def make_handler(hw: Hardware):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, body, mime="application/json", status=200, headers=None) -> None:
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (headers or {}).items():
                self.send_header(k, str(v))
            self.end_headers()
            self.wfile.write(body)

        def picture(self, jpeg: bytes, stamp, seq) -> None:
            self.reply(jpeg, "image/jpeg", headers={} if stamp is None else
                       {"X-Frame-Time": f"{stamp:.6f}", "X-Frame-Seq": seq})

        def handle_safely(self, route) -> None:
            try:
                # loopback names only, on any port (an ssh forward may use another one); a web page elsewhere can
                # neither rebind its name to us nor send the X-Arm-Client header without our consent
                if self.headers.get("Host", "").rsplit(":", 1)[0] not in ("127.0.0.1", "localhost"):
                    raise HardwareError("bad_request", "只接受本机或 SSH 转发的访问")
                url = urlsplit(self.path)
                if not url.path.startswith(PREFIX + "/"):
                    raise HardwareError("not_found", "接口都在 /api/v1/ 下")
                route(url.path[len(PREFIX) + 1:].split("/"), {k: v[-1] for k, v in parse_qs(url.query).items()})
            except HardwareError as exc:
                self.reply(dict(error=exc.to_dict()), status=exc.status)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as exc:                             # noqa: BLE001
                import traceback
                traceback.print_exc()
                self.reply(dict(error=dict(code="failed", message=f"{type(exc).__name__}: {exc}", detail={})), status=500)

        def do_GET(self):
            self.handle_safely(self.get)

        def do_POST(self):
            self.handle_safely(self.post)

        def get(self, path, q) -> None:
            if path == ["info"]:
                return self.reply(hw.info())
            if path == ["motion", "state"]:
                return self.reply(hw.motion.state())
            if path == ["motion", "precise"]:
                return self.reply(hw.motion.precise())
            if path[:2] == ["motion", "run"] and len(path) == 3:
                return self.reply(hw.motion.query(path[2], _float(q, "wait_s", 0)))
            if path == ["camera", "frame"]:
                f = hw.camera.frame(_float(q, "after"))
                return self.picture(f.jpeg, f.stamp, f.seq)
            if path == ["models"]:
                return self.reply(dict(models=hw.models.info()))
            if path[0] == "models" and len(path) == 3 and path[2] in ("detect", "image"):
                r, jpeg = hw.detect(path[1], _float(q, "after"), _float(q, "conf", M.CONF))
                return self.image(path[1], r, jpeg) if path[2] == "image" else self.detection(r, jpeg)
            raise HardwareError("not_found", f"没有接口 GET {'/'.join(path)}")

        def detection(self, r, jpeg) -> None:
            self.reply(dict(r, image_jpeg_b64=base64.b64encode(jpeg).decode()))

        def image(self, name, r, jpeg) -> None:
            drawn = C.Frame(hw.models.get(name).draw(M.decode(jpeg), r["results"]), r["stamp"] or 0, r["seq"] or 0)
            self.picture(drawn.jpeg, r["stamp"], r["seq"])

        def body(self, limit: int) -> bytes:
            if not self.headers.get("X-Arm-Client"):
                raise HardwareError("bad_request", "POST 要带 X-Arm-Client 头")
            try:
                n = int(self.headers.get("Content-Length", 0))
            except ValueError:
                n = -1
            if not 0 <= n <= limit:
                raise HardwareError("bad_request", f"请求体不能超过 {limit} 字节")
            return self.rfile.read(n)

        def json(self) -> dict:
            try:
                data = json.loads(self.body(MAX_JSON) or b"{}")
            except ValueError as exc:
                raise HardwareError("bad_request", f"不是合法 JSON：{exc}") from exc
            if not isinstance(data, dict):
                raise HardwareError("bad_request", "请求必须是 JSON 对象")
            return data

        def post(self, path, q) -> None:
            if path == ["mic", "transcribe"]:
                return self.reply(hw.speech.transcribe(self.body(MAX_WAV)))
            if path[0] == "models" and len(path) == 3 and path[2] == "detect":
                r, jpeg = hw.detect(path[1], conf=_float(q, "conf", M.CONF), jpeg=self.body(MAX_IMAGE))
                return self.detection(r, jpeg)
            b = self.json()
            if path == ["motion", "lease"]:
                return self.reply(hw.motion.lease(b.get("owner"), b.get("action")))
            if path == ["motion", "run"]:
                return self.reply(hw.motion.submit(b))
            if path == ["motion", "stop"]:
                return self.reply(hw.motion.stop())
            if path == ["motion", "signal"]:
                return self.reply(hw.motion.signal(b.get("led"), b.get("beep_ms")))
            if path == ["motion", "touch"]:
                return self.reply(hw.motion.touch(b))
            if path == ["mic", "record"]:
                wav, level = hw.mic.record(b.get("seconds", 3))
                return self.reply(wav, "audio/wav", headers={"X-Mean-Db": level["mean_db"], "X-Peak-Db": level["peak_db"]})
            raise HardwareError("not_found", f"没有接口 POST {'/'.join(path)}")
    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True


def poll(control, closed: threading.Event) -> None:
    while not closed.wait(0.3):
        control.refresh()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--hardware", action="store_true", help="真机械臂、真相机、真麦克风")
    p.add_argument("--port", type=int, default=PORT)
    p.add_argument("--device", type=int, default=0, help="/dev/video 编号")
    p.add_argument("--mic", help="录音设备，如 plughw:1,0；默认取 arecord -l 的第一个")
    p.add_argument("--image", type=Path, help="不接硬件时用的画面")
    p.add_argument("--output", type=Path)
    a = p.parse_args(argv)
    folder = a.output or ROOT / "data" / "hardware" / time.strftime("%Y%m%d_%H%M%S")
    with ExitStack() as stack:
        arm = None
        if a.hardware:
            from hardware.motion import core
            stack.enter_context(core.safe_arm.exclusive_lock())
            arm = core.safe_arm.Arm(core.safe_arm.load_config(core.safe_arm.DEFAULT_CONFIG))
            cam = C.UsbCamera(a.device)
        else:
            cam = C.StillCamera(M.decode(a.image.read_bytes()) if a.image else None)
        stack.callback(cam.close)
        control = MO.core.Controller(folder, arm=arm, hardware=a.hardware, camera=cam)
        closed = threading.Event()
        stack.callback(closed.set)
        stack.callback(control.stop)
        threading.Thread(target=poll, args=(control, closed), daemon=True).start()
        hw = Hardware(MO.Motion(control), cam, M.Models(), MI.Mic(a.mic), node="board" if a.hardware else "fake")
        stack.callback(hw.speech.worker.shutdown)
        server = Server(("127.0.0.1", a.port), make_handler(hw))
        stack.callback(server.server_close)
        print(f"hardware [{control.mode}] http://127.0.0.1:{a.port}{PREFIX}/info   records: {folder}", flush=True)
        import signal
        signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
