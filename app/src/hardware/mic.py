"""One recording from a USB microphone on the board.

The wrist camera offers one (card "Camera", mono, 8-48 kHz) but it delivers only circuit noise: a recording during
beeps and gripper moves is no louder than silence (2026-12-10, docs/current/05). `--mic plughw:1,0` picks another.

Records only while asked to and keeps nothing. 16 kHz mono 16-bit is what the speech model takes.
"""
from __future__ import annotations

import array
import io
import math
import re
import shutil
import subprocess
import threading
import wave

from . import HardwareError

RATE = 16000
MAX_S = 14.0             # the speech model's input is 14.78 s


def level_db(pcm: bytes) -> dict:
    """Mean and peak level in dBFS."""
    v = array.array("h", pcm[:len(pcm) // 2 * 2])
    if not v:
        return dict(mean_db=None, peak_db=None)
    db = lambda x: round(20 * math.log10(max(x, 1) / 32768), 1)
    return dict(mean_db=db(math.sqrt(sum(x * x for x in v) / len(v))), peak_db=db(max(abs(x) for x in v)))


def to_wav(pcm: bytes, rate: int = RATE) -> bytes:
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(rate)
        w.writeframes(pcm)
    return out.getvalue()


class Mic:
    def __init__(self, device: str | None = None):
        self.lock = threading.Lock()
        self.device, self.name = (device, device) if device else self._find()

    @staticmethod
    def _find() -> tuple[str | None, str]:
        if not shutil.which("arecord"):
            return None, "没有 arecord"
        out = subprocess.run(["arecord", "-l"], capture_output=True, text=True, check=False, timeout=5).stdout
        m = re.search(r"^card (\d+): .*?\[(.*?)\], device (\d+):", out, re.M)
        return (f"plughw:{m[1]},{m[3]}", m[2]) if m else (None, "没有录音设备")

    def info(self) -> dict:
        return dict(available=self.device is not None, device=self.device, name=self.name, rate=RATE, max_s=MAX_S)

    def record(self, seconds: float) -> tuple[bytes, dict]:
        """(wav bytes, level)"""
        if self.device is None:
            raise HardwareError("unavailable", f"麦克风不可用：{self.name}")
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not 0.5 <= seconds <= MAX_S:
            raise HardwareError("bad_request", f"录音时长只允许 0.5–{MAX_S} s")
        if not self.lock.acquire(blocking=False):
            raise HardwareError("busy", "正在录音")
        try:
            n = int(seconds * RATE)
            r = subprocess.run(["arecord", "-q", "-D", self.device, "-t", "raw", "-f", "S16_LE", "-r", str(RATE), "-c", "1",
                                "-s", str(n)], capture_output=True, timeout=seconds + 5, check=False)
        except subprocess.TimeoutExpired as exc:
            raise HardwareError("failed", "录音超时") from exc
        finally:
            self.lock.release()
        if r.returncode or not r.stdout:
            raise HardwareError("failed", f"录音失败：{r.stderr.decode(errors='replace').strip()[:200]}")
        return to_wav(r.stdout), level_db(r.stdout)
