"""One lazy WeNet session per hardware service, owned by one worker thread."""
import io
import tempfile
import threading
import time
import wave
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from . import HardwareError
from .mic import RATE

MAX_FRAMES = RATE * 1478 // 100
MAX_WAV = MAX_FRAMES * 2 + 65536


def validate(wav):
    try:
        with wave.open(io.BytesIO(wav), "rb") as stream:
            n = stream.getnframes()
            if (stream.getnchannels(), stream.getsampwidth(), stream.getframerate()) != (1, 2, RATE):
                raise HardwareError("bad_request", "需要 16 kHz 单声道 16 位 PCM WAV")
            if not 0 < n <= MAX_FRAMES or len(stream.readframes(n + 1)) != n * 2:
                raise HardwareError("bad_request", "WAV 为空、截断或超过 14.78 秒")
    except (wave.Error, EOFError, ValueError, OSError) as exc:
        raise HardwareError("bad_request", "无法解析 WAV") from exc


class Speech:
    def __init__(self):
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="wenet")
        self.lock = threading.Lock()
        self.model = None

    def transcribe(self, wav):
        validate(wav)
        if not self.lock.acquire(blocking=False):
            raise HardwareError("busy", "正在转写另一段录音")
        try:
            return self.worker.submit(self._run, wav).result()
        finally:
            self.lock.release()

    def _run(self, wav):
        if self.model is None:
            try:
                from audio import asr
                self.model = asr.load()
            except Exception as exc:
                raise HardwareError("unavailable", "WeNet 模型或运行环境不可用") from exc
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "input.wav"
            path.write_bytes(wav)
            start = time.perf_counter()
            try:
                text = self.model.transcribe(str(path))
            except Exception as exc:
                raise HardwareError("failed", "语音转写失败") from exc
            return dict(text=text, seconds=round(time.perf_counter() - start, 4))
