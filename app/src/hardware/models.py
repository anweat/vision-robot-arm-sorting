"""The vision models on the NPU, each behind the same small interface and each in its own thread.

An InferSession only works in the thread that created it (docs/current/05, 2026-10-16: sharing one across threads
crashes, one session per thread runs three models at once), so every model gets one worker thread that loads it
and runs every request for it.

All return the same fields: label, category, conf, bbox [x0, y0, x1, y1] in pixels of the returned image.
`gesture` classifies the whole view, so it returns one row: bbox is the part it looked at, category is None, and
`probs` holds all four. It always names one of the four, hand or no hand.
"""
from __future__ import annotations

import queue
import sys
import threading
import time
from concurrent.futures import Future
from pathlib import Path

import cv2
import numpy as np

from . import HardwareError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vision"))


def _blocks4():
    import blocks_detector as B
    det = B.BlocksDetector()
    run = lambda image, conf: [dict(label=d["category"], **d) for d in det.detect(image, conf=conf)]
    return run, B.draw, dict(about="本组训练的四类贴纸方块模型（YOLOv8n）", labels=list(B.CLASSES), backend=det.backend)


def _official():
    import official_garbage as O
    det = O.OfficialGarbage()
    return (lambda image, conf: det.detect(image, conf=conf)), O.draw, \
        dict(about="课程官方垃圾模型（YOLOv5s，三类）", labels=list(O.LABELS), backend="om")


# 2026-10-16, about 100 frames of each gesture in one session: 92 % right on the central 80 % of the wrist picture,
# 71 % on all of it (the background misleads it), and below 70 % the thumb of "like" is cut off.
GESTURE_VIEW = 0.8


def gesture_view(width: int, height: int) -> list[int]:
    dx, dy = round(width * (1 - GESTURE_VIEW) / 2), round(height * (1 - GESTURE_VIEW) / 2)
    return [dx, dy, width - dx, height - dy]


def _gesture():
    import gesture as G
    net = G.Gesture()

    def run(image, conf):
        x0, y0, x1, y1 = box = gesture_view(image.shape[1], image.shape[0])
        r = net.classify(image[y0:y1, x0:x1])
        row = dict(label=r["label"], category=None, conf=r["confidence"], bbox=box, probs=r["probs"])
        return [row] if row["conf"] >= conf else []
    from official_garbage import draw
    return run, draw, dict(about="课程手势模型（HRNet，整图四分类）", labels=list(net.labels), backend="om")


MODELS = dict(blocks4=_blocks4, official=_official, gesture=_gesture)
CONF = 0.25


class Model:
    def __init__(self, name: str, load):
        self.name, self.state, self.error, self.about = name, "loading", "", {}
        self.load_s = None
        self.jobs: queue.Queue = queue.Queue()
        self.ready = threading.Event()
        self._draw = None
        threading.Thread(target=self._run, args=(load,), daemon=True, name=f"model-{name}").start()

    def _run(self, load) -> None:
        began = time.perf_counter()
        try:
            run, self._draw, self.about = load()
            run(np.zeros((480, 640, 3), np.uint8), CONF)         # the first inference is slow; do it now
            self.state, self.load_s = "ready", round(time.perf_counter() - began, 2)
        except Exception as exc:                                 # noqa: BLE001  one model missing must not stop the other
            self.state, self.error = "unavailable", f"{type(exc).__name__}: {exc}"
        self.ready.set()
        while True:
            image, conf, done = self.jobs.get()
            if self.state != "ready":
                done.set_exception(HardwareError("unavailable", f"模型 {self.name} 不可用：{self.error}"))
                continue
            try:
                t = time.perf_counter()
                found = run(image, conf)
                done.set_result((found, round(time.perf_counter() - t, 4)))
            except Exception as exc:                             # noqa: BLE001
                done.set_exception(HardwareError("failed", f"模型 {self.name} 推理失败：{exc}"))

    def detect(self, image: np.ndarray, conf: float = CONF, timeout_s: float = 60) -> tuple[list[dict], float]:
        """(detections, inference seconds)"""
        done: Future = Future()
        self.jobs.put((image, conf, done))
        return done.result(timeout=timeout_s)

    def draw(self, image: np.ndarray, found: list[dict]) -> np.ndarray:
        return self._draw(image, found) if self._draw else image

    def info(self) -> dict:
        return dict(name=self.name, state=self.state, error=self.error, load_s=self.load_s, **self.about)


class Models:
    def __init__(self, loaders: dict | None = None):
        self.models = {n: Model(n, load) for n, load in (MODELS if loaders is None else loaders).items()}

    def get(self, name: str) -> Model:
        if name not in self.models:
            raise HardwareError("not_found", f"没有模型 {name}；有：{', '.join(self.models)}")
        return self.models[name]

    def info(self) -> list[dict]:
        return [m.info() for m in self.models.values()]


def decode(jpeg: bytes) -> np.ndarray:
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) if jpeg else None
    if image is None:
        raise HardwareError("bad_request", "不是可以读的图片（JPEG/PNG）")
    return image
