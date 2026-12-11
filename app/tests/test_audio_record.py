"""The computer-side recorder (doc 55 语2): format checks, file input, and the no-backend message."""
import io
import sys
import tempfile
import unittest
import wave
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from audio import record as R   # noqa: E402


def wav(rate=16000, channels=1, width=2, seconds=0.1) -> bytes:
    out = io.BytesIO()
    with wave.open(out, "wb") as w:
        w.setnchannels(channels)
        w.setsampwidth(width)
        w.setframerate(rate)
        w.writeframes(b"\x00" * int(rate * seconds) * channels * width)
    return out.getvalue()


class FormatTest(unittest.TestCase):
    def test_seconds_are_bounded(self):
        self.assertEqual(R.seconds_checked(3), 3.0)
        for bad in (0.4, 14.1, True, "3"):
            with self.assertRaises(R.RecordError):
                R.seconds_checked(bad)

    def test_to_wav_has_the_interface_format(self):
        with wave.open(io.BytesIO(R.to_wav(b"\x00\x00" * 100))) as w:
            self.assertEqual((w.getframerate(), w.getnchannels(), w.getsampwidth()), (16000, 1, 2))

    def test_a_file_in_the_right_format_passes_through(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "ok.wav"
            data = wav()
            f.write_bytes(data)
            self.assertEqual(R.from_file(f), data)

    def test_a_file_in_the_wrong_format_is_refused_with_the_reason(self):
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "48k.wav"
            f.write_bytes(wav(rate=48000))
            with self.assertRaises(R.RecordError) as e:
                R.from_file(f)
            self.assertIn("48000 Hz", str(e.exception))


class NoBackendTest(unittest.TestCase):
    def test_no_backend_says_what_to_install(self):
        real_sd, real_which = R._via_sounddevice, R.shutil.which
        R._via_sounddevice = lambda s: (_ for _ in ()).throw(ImportError("no sounddevice"))
        R.shutil.which = lambda name: None
        try:
            with self.assertRaises(R.RecordError) as e:
                R.record(1)
        finally:
            R._via_sounddevice, R.shutil.which = real_sd, real_which
        self.assertIn("sounddevice", str(e.exception))


if __name__ == "__main__":
    unittest.main()
