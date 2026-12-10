"""The wrist camera: sole owner of /dev/video*, frames with their capture time, JPEG made only when asked for.

Every frame carries `stamp` (time.time() of this machine, from the driver's own capture timestamp where it has
one) so a caller can ask for a frame captured after the arm came to rest: `frame(after=t)`. The camera itself
does not know whether the arm is still.
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import HardwareError

QUALITY = 90
FRESH_S = 2.0            # the motion gate: the real arm does not move on an older picture


@dataclass
class Frame:
    image: np.ndarray
    stamp: float
    seq: int
    _jpeg: bytes | None = field(default=None, repr=False)

    @property
    def jpeg(self) -> bytes:
        if self._jpeg is None:
            ok, buf = cv2.imencode(".jpg", self.image, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
            if not ok:
                raise HardwareError("failed", "画面编码失败")
            self._jpeg = buf.tobytes()
        return self._jpeg


class Camera:
    """Latest frame in memory; a subclass's `run` publishes."""
    kind = "none"

    def __init__(self):
        self.cond = threading.Condition()
        self.latest: Frame | None = None
        self.error = ""
        self.closed = threading.Event()

    def publish(self, image: np.ndarray, stamp: float) -> None:
        with self.cond:
            self.latest = Frame(image, stamp, (self.latest.seq if self.latest else 0) + 1)
            self.error = ""
            self.cond.notify_all()

    def frame(self, after: float | None = None, timeout_s: float = 4.0) -> Frame:
        """The latest frame; with `after`, the first one captured later than that."""
        want = after if after is not None else time.time() - FRESH_S
        with self.cond:
            if not self.cond.wait_for(lambda: self.latest is not None and self.latest.stamp > want, timeout=timeout_s):
                raise HardwareError("stale", f"{timeout_s} s 内没有等到新画面" + (f"：{self.error}" if self.error else ""),
                                    latest=self.latest.stamp if self.latest else None, after=after)
            return self.latest

    def fresh(self) -> bool:
        with self.cond:
            return self.latest is not None and 0 <= time.time() - self.latest.stamp < FRESH_S

    def info(self) -> dict:
        with self.cond:
            f = self.latest
            return dict(kind=self.kind, size=[f.image.shape[1], f.image.shape[0]] if f else None,
                        seq=f.seq if f else 0, stamp=f.stamp if f else None,
                        age_s=round(time.time() - f.stamp, 3) if f else None, error=self.error)

    def close(self) -> None:
        self.closed.set()


class UsbCamera(Camera):
    kind = "usb"

    def __init__(self, device: int = 0, size=(640, 480), fps: int = 30):
        super().__init__()
        self.device, self.size, self.fps = device, size, fps
        self.thread = threading.Thread(target=self.run, daemon=True, name="camera")
        self.thread.start()

    def _open(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        for prop, value in ((cv2.CAP_PROP_FRAME_WIDTH, self.size[0]), (cv2.CAP_PROP_FRAME_HEIGHT, self.size[1]),
                            (cv2.CAP_PROP_FPS, self.fps), (cv2.CAP_PROP_BUFFERSIZE, 1)):
            cap.set(prop, value)
        return cap

    @staticmethod
    def _stamp(cap) -> float:
        """The driver stamps buffers with the monotonic clock; fall back to now if it does not look like one."""
        age = time.monotonic() - cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        return time.time() - (age if 0 <= age < 1 else 0)

    def run(self) -> None:
        cap = self._open()
        while not self.closed.is_set():
            ok, image = cap.read()
            if ok and image is not None:
                self.publish(image, self._stamp(cap))
                continue
            with self.cond:
                self.error = f"/dev/video{self.device} 读不到画面（被别的程序占用，或线松了）"
            cap.release()
            self.closed.wait(1.0)
            cap = self._open()
        cap.release()

    def close(self) -> None:
        super().close()
        self.thread.join(timeout=3)


class StillCamera(Camera):
    """Repeats one picture with a fresh stamp: tests and trying the interface without the board."""
    kind = "still"

    def __init__(self, image: np.ndarray | None = None, fps: float = 20):
        super().__init__()
        self.image = image if image is not None else np.full((480, 640, 3), 128, np.uint8)
        self.period = 1 / fps
        threading.Thread(target=self.run, daemon=True).start()

    def run(self) -> None:
        while not self.closed.is_set():
            self.publish(self.image, time.time())
            self.closed.wait(self.period)
