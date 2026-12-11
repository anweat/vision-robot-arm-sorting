"""Record a sentence on the computer (doc 55 语2): 16 kHz, mono, 16-bit, 0.5-14 s — the same WAV the board's
`mic/record` returns, so the speech model takes either unchanged.

    python app/src/audio/record.py --out data/voice/say.wav --seconds 3
    python app/src/audio/record.py --file someone_else.wav --out data/voice/say.wav   # check a file instead

Backends, in order: `sounddevice` (pip install sounddevice), then `arecord` on Linux. When neither is there the
message says what to install; a missing microphone permission surfaces as a recording error with the driver's
own words, not a crash. `--file` only checks the format — it does not transcode, so a test can pass a WAV.
"""
from __future__ import annotations

import argparse
import io
import shutil
import subprocess
import sys
import wave
from pathlib import Path

RATE = 16000             # the speech model's input, and what the board records
CHANNELS = 1
SAMPLE_WIDTH = 2         # bytes per sample: 16-bit
MIN_S, MAX_S = 0.5, 14.0


class RecordError(RuntimeError):
    """No backend, no permission, or a file in the wrong format — the message says which."""


def seconds_checked(seconds) -> float:
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)) or not MIN_S <= seconds <= MAX_S:
        raise RecordError(f"录音时长只允许 {MIN_S}–{MAX_S} s，收到 {seconds!r}")
    return float(seconds)


def to_wav(pcm: bytes, rate: int = RATE) -> bytes:
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(CHANNELS)
        w.setsampwidth(SAMPLE_WIDTH)
        w.setframerate(rate)
        w.writeframes(pcm)
    return out.getvalue()


def _via_sounddevice(seconds: float) -> bytes:
    import sounddevice as sd        # ImportError is the "not installed" signal
    try:
        data = sd.rec(int(round(seconds * RATE)), samplerate=RATE, channels=CHANNELS, dtype="int16")
        sd.wait()
    except Exception as exc:        # no device, no permission, device busy: the driver's own words
        raise RecordError(f"录音失败：{exc}") from exc
    return data.tobytes()


def _via_arecord(seconds: float) -> bytes:
    n = int(round(seconds * RATE))
    r = subprocess.run(["arecord", "-q", "-t", "raw", "-f", "S16_LE", "-r", str(RATE), "-c", str(CHANNELS),
                        "-s", str(n)], capture_output=True, timeout=seconds + 5, check=False)
    if r.returncode or not r.stdout:
        raise RecordError(f"arecord 录音失败：{r.stderr.decode(errors='replace').strip()[:200] or '没有输出'}")
    return r.stdout


def record(seconds: float = 3.0) -> bytes:
    """A WAV of `seconds` from the default microphone."""
    seconds = seconds_checked(seconds)
    try:
        return to_wav(_via_sounddevice(seconds))
    except ImportError:
        pass
    if shutil.which("arecord"):
        return to_wav(_via_arecord(seconds))
    raise RecordError("没有可用的录音后端：装 sounddevice（pip install sounddevice），Linux 上也可用 arecord")


def from_file(path) -> bytes:
    """Check a WAV is what the recording interface would produce, and return it unchanged."""
    data = Path(path).read_bytes()
    try:
        with wave.open(io.BytesIO(data)) as w:
            got = (w.getframerate(), w.getnchannels(), w.getsampwidth())
    except wave.Error as exc:
        raise RecordError(f"{path} 不是可读的 WAV：{exc}") from exc
    want = (RATE, CHANNELS, SAMPLE_WIDTH)
    if got != want:
        raise RecordError(f"{path} 是 {got[0]} Hz / {got[1]} 声道 / {got[2] * 8} 位；"
                          f"录音接口要 {want[0]} Hz / 单声道 / {want[2] * 8} 位")
    return data


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, required=True, help="where to write the WAV")
    p.add_argument("--seconds", type=float, default=3.0)
    p.add_argument("--file", type=Path, help="read this WAV instead of recording (format is checked)")
    a = p.parse_args(argv)
    try:
        data = from_file(a.file) if a.file else record(a.seconds)
    except RecordError as exc:
        print(f"！{exc}", file=sys.stderr)
        return 1
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_bytes(data)
    print(f"{a.out}  {len(data)} 字节  {RATE} Hz / 单声道 / 16 位")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
