"""Client of the hardware service; standard library only, the same on the board and on the computer.

    python app/src/hardware/client.py info
    python app/src/hardware/client.py state
    python app/src/hardware/client.py frame  --out frame.jpg
    python app/src/hardware/client.py detect blocks4 --out seen.jpg       # results + the picture the model saw
    python app/src/hardware/client.py detect official --file some.jpg     # run the board's model on a picture
    python app/src/hardware/client.py mic 3  --out voice.wav
    python app/src/hardware/client.py move 1 3                            # MOVES THE ARM: joint 1 by +3 deg
    python app/src/hardware/client.py stop

Address: --url, else $ARM_HARDWARE, else http://127.0.0.1:18766 (the forward made by
`ssh -N -L 18766:127.0.0.1:8766 root@192.168.137.100`).

    hw = Client()
    r = hw.detect("blocks4");  r["results"];  r["jpeg"]
    with hw.control("me") as arm:                 # takes the lease, keeps it alive, gives it back
        arm.move([[90, 105, 5, 5, 92, None]], speed_deg_s=20)
        arm.gripper("open")
"""
from __future__ import annotations

import argparse
import base64
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from pathlib import Path

URL = "http://127.0.0.1:18766"


class RemoteError(RuntimeError):
    def __init__(self, code: str, message: str, detail: dict | None = None):
        super().__init__(f"[{code}] {message}")
        self.code, self.message, self.detail = code, message, detail or {}


class Client:
    def __init__(self, url: str | None = None):
        self.url = (url or os.environ.get("ARM_HARDWARE") or URL).rstrip("/")
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # never through a proxy

    def call(self, path: str, body=None, timeout: float = 40) -> tuple[bytes, dict]:
        """(body, headers); `body`: None = GET, dict = JSON, bytes = as they are."""
        data = body if body is None or isinstance(body, bytes) else json.dumps(body).encode()
        req = urllib.request.Request(f"{self.url}/api/v1/{path}", data=data, headers={"X-Arm-Client": "1"})
        if path == "mic/transcribe":
            req.add_header("Content-Type", "audio/wav")
        try:
            with self.opener.open(req, timeout=timeout) as r:
                return r.read(), dict(r.headers)
        except urllib.error.HTTPError as exc:
            raw = exc.read()
            try:
                e = json.loads(raw)["error"]
            except (ValueError, KeyError, TypeError):
                raise RemoteError("failed", f"HTTP {exc.code}") from exc
            raise RemoteError(e["code"], e["message"], e.get("detail")) from exc
        except OSError as exc:
            raise RemoteError("offline", f"连不上 {self.url}：{exc}") from exc

    def json(self, path: str, body=None, timeout: float = 40) -> dict:
        return json.loads(self.call(path, body, timeout)[0])

    # ---- camera, models, microphone -----------------------------------------------------------------------
    def info(self) -> dict:
        return self.json("info")

    def frame(self, after: float | None = None) -> dict:
        """{jpeg, stamp, seq}; `after`: captured later than that (the board's clock, as in state()["t"])."""
        jpeg, h = self.call("camera/frame" + (f"?after={after!r}" if after is not None else ""))
        return dict(jpeg=jpeg, stamp=float(h["X-Frame-Time"]), seq=int(h["X-Frame-Seq"]))

    def detect(self, model: str, after: float | None = None, conf: float = 0.25, image: bytes | None = None) -> dict:
        """{results, jpeg, stamp, seq, size, timing}: `jpeg` is the very picture the model saw.
        `image`: run the model on this picture instead of the camera's."""
        path = f"models/{model}/detect?conf={conf}" + (f"&after={after!r}" if after is not None and image is None else "")
        r = self.json(path, image)
        return dict(r, jpeg=base64.b64decode(r.pop("image_jpeg_b64")))

    def detect_image(self, model: str, after: float | None = None, conf: float = 0.25) -> bytes:
        """A new frame with the boxes drawn on it."""
        return self.call(f"models/{model}/image?conf={conf}" + (f"&after={after!r}" if after is not None else ""))[0]

    def transcribe(self, wav: bytes) -> dict:
        """Upload a WAV directly, without opening a microphone."""
        return self.json("mic/transcribe", wav)

    def record(self, seconds: float = 3) -> dict:
        wav, h = self.call("mic/record", dict(seconds=seconds))
        return dict(wav=wav, mean_db=float(h["X-Mean-Db"]), peak_db=float(h["X-Peak-Db"]))

    # ---- motion -------------------------------------------------------------------------------------------
    def state(self) -> dict:
        return self.json("motion/state")

    def precise(self) -> dict:
        """Read-only: joint angles from the raw servo position (~0.1°) rather than whole degrees."""
        return self.json("motion/precise")

    def stop(self) -> dict:
        return self.json("motion/stop", {})

    def signal(self, led=None, beep_ms=None) -> dict:
        return self.json("motion/signal", dict(led=led, beep_ms=beep_ms))

    def wait_still(self, settle_s: float = 0.4, tolerance_deg: float = 1, timeout_s: float = 10) -> dict:
        """The state once two readbacks `settle_s` apart agree; a frame with after=state["t"] shows that pose."""
        end, last = time.monotonic() + timeout_s, self.state()
        while time.monotonic() < end:
            time.sleep(settle_s)
            now = self.state()
            if not now["moving"] and not last["moving"] and now["observed_at"] > last["observed_at"] and None not in \
                    now["readback_deg"] + last["readback_deg"] and \
                    max(abs(a - b) for a, b in zip(now["readback_deg"], last["readback_deg"])) <= tolerance_deg:
                return now
            last = now
        raise RemoteError("failed", f"{timeout_s} s 内手臂没有静止")

    def control(self, owner: str = "client") -> "Arm":
        return Arm(self, owner)


class Arm:
    """Holds the lease while in the `with` block. If this process dies, the arm stops about 2 s later."""

    def __init__(self, client: Client, owner: str):
        self.client, self.owner = client, f"{owner}-{uuid.uuid4().hex[:6]}"
        self.closed = threading.Event()

    def _lease(self, action: str) -> dict:
        return self.client.json("motion/lease", dict(owner=self.owner, action=action), timeout=5)

    def __enter__(self) -> "Arm":
        self._lease("claim")
        threading.Thread(target=self._beat, daemon=True).start()
        return self

    def __exit__(self, *exc) -> None:
        self.closed.set()
        try:
            self._lease("release")
        except RemoteError:
            if exc[0] is None:
                raise

    def _beat(self) -> None:
        while not self.closed.wait(0.5):
            try:
                self._lease("beat")
            except RemoteError:
                pass          # a lapsed lease is not revived; the next move reports lease_lost

    def claim(self) -> dict:
        """Take control again after a failed move (the service drops the lease on resistance)."""
        return self._lease("claim")

    def run(self, timeout_s: float = 180, **body) -> dict:
        """Submit one move and wait for it. A dropped connection asks again for the same request, which never moves
        twice. Raises RemoteError if the move did not finish; `detail["run"]` is the move's record."""
        body = dict(dict(request_id=uuid.uuid4().hex, owner=self.owner), **{k: v for k, v in body.items() if v is not None})
        end = time.monotonic() + timeout_s
        r, sent = None, False
        while time.monotonic() < end:
            try:
                if not sent:
                    r, sent = self.client.json("motion/run", body, timeout=10), True
                if r.get("dry") or r["state"] != "running":
                    break
                r = self.client.json(f"motion/run/{r['id']}?wait_s=5", timeout=15)
            except RemoteError as exc:
                if exc.code != "offline":
                    raise
                time.sleep(0.3)
        if r is None or (not r.get("dry") and r["state"] == "running"):
            raise RemoteError("failed", f"{timeout_s} s 内动作没有结束", dict(run=r))
        if not r.get("dry") and r["state"] != "done":
            raise RemoteError(r["error"]["code"], r["error"]["message"], dict(run=r))
        return r

    def move(self, waypoints_deg: list, **kw) -> dict:
        return self.run(waypoints_deg=waypoints_deg, **kw)

    def gripper(self, action: str, **kw) -> dict:
        return self.run(gripper=action, **kw)

    def touch(self, max_cm: float = 3.0, **kw) -> dict:
        """Lower the tip until something holds it. **Moves the arm**; needs the lease this Arm holds."""
        body = dict(dict(owner=self.owner, max_cm=max_cm), **kw)
        return self.client.json("motion/touch", body, timeout=180)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url")
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("info", "state", "stop"):
        sub.add_parser(name)
    f = sub.add_parser("frame")
    d = sub.add_parser("detect")
    d.add_argument("model")
    d.add_argument("--conf", type=float, default=0.25)
    d.add_argument("--file", type=Path, help="对这张图片推理，而不是相机画面")
    m = sub.add_parser("mic")
    m.add_argument("seconds", type=float, nargs="?", default=3)
    for q, name in ((f, "frame.jpg"), (d, None), (m, "voice.wav")):
        q.add_argument("--out", type=Path, default=name)
    j = sub.add_parser("move", help="会动臂：一个关节转几度")
    j.add_argument("joint", type=int, choices=range(1, 7))
    j.add_argument("delta", type=int)
    j.add_argument("--speed", type=float, default=10)
    j.add_argument("--dry", action="store_true", help="只检查，不动")
    a = p.parse_args(argv)
    hw = Client(a.url)
    show = lambda x: print(json.dumps(x, ensure_ascii=False, indent=1))
    try:
        if a.cmd in ("info", "state", "stop"):
            show(getattr(hw, a.cmd)())
        elif a.cmd == "frame":
            r = hw.frame()
            a.out.write_bytes(r.pop("jpeg"))
            show(dict(r, out=str(a.out)))
        elif a.cmd == "detect":
            r = hw.detect(a.model, conf=a.conf, image=a.file.read_bytes() if a.file else None)
            jpeg = r.pop("jpeg")
            if a.out:
                a.out.write_bytes(jpeg)
                r["out"] = str(a.out)
            show(r)
        elif a.cmd == "mic":
            r = hw.record(a.seconds)
            a.out.write_bytes(r.pop("wav"))
            show(dict(r, out=str(a.out)))
        elif a.cmd == "move":
            now = hw.state()["readback_deg"]
            goal = [None] * 6
            goal[a.joint - 1] = now[a.joint - 1] + a.delta
            with hw.control("cli") as arm:
                show(arm.move([goal], speed_deg_s=a.speed, start_deg=now, dry=a.dry or None))
    except RemoteError as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
