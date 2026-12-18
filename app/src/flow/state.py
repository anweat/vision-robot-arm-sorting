"""Session state in `<session>/state.json`, shared by a whole script and by single steps (doc 55 流4).

A step run on its own reads what the script left behind: the towers, where each block went and why, the bin
counts kept across runs (`flow/bins.py`) and the hash of the parameters in force (`params/compute.py`). It is a
record, not a resume: nothing here moves the arm or changes a step's inputs.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

FILE = "state.json"
VERSION = 1
COUNTS = ("sorted", "missed", "skipped", "alarms")


def params_sha256() -> str | None:
    """The hash of the parameters in force; None when the params layer is not importable (a bare test)."""
    try:
        from params import compute
        return compute.current().hash()
    except Exception:
        return None


class FlowState:
    def __init__(self, sess, params: str | None = None):
        self.sess = sess
        self.path = Path(sess.path) / FILE
        self.data = self._read()
        self.data.setdefault("version", VERSION)
        self.data.setdefault("session", Path(sess.path).name)
        self.data.setdefault("started_at", round(time.time(), 3))
        counts = self.data.setdefault("counts", {})
        for key in COUNTS:
            counts.setdefault(key, 0)
        self.data.setdefault("blocks", {})
        self.data.setdefault("towers", [])
        self.data.setdefault("sorted", [])
        self.data.setdefault("bin_counts", {})
        sha = params or params_sha256()
        if sha:
            self.data["params_sha256"] = sha
        self.save()

    def _read(self) -> dict:
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return {}
        return data if isinstance(data, dict) else {}

    def save(self) -> Path:
        self.data["updated_at"] = round(time.time(), 3)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.data, ensure_ascii=False, indent=1, sort_keys=True) + "\n",
                             encoding="utf-8")
        return self.path

    @property
    def counts(self) -> dict:
        return self.data["counts"]

    def capture(self, ctx) -> None:
        """The towers and the blocks already put down, as they stand now."""
        self.data["towers"] = list(getattr(ctx, "tower", []) or [])
        self.data["sorted"] = list(getattr(ctx, "sorted", []) or [])
        self.save()

    def record(self, name: str, result: str, bin: str | None = None, reason: str | None = None,
               counts: dict | None = None) -> None:
        """One block's outcome; `counts` keeps the run's tallies in the same file."""
        if result in self.data["counts"]:
            self.data["blocks"][name] = dict(result=result, bin=bin, reason=reason or "",
                                             at=round(time.time(), 3))
        for key in COUNTS:
            if counts is not None:
                self.data["counts"][key] = int(counts.get(key, 0) or 0)
        self.save()

    def sync_bin_counts(self, design: str | None, root=None) -> None:
        """The counts `flow/bins.py` keeps across runs, for the design this scene uses."""
        from flow import bins as FB
        self.data["bin_counts"] = FB.counts(design, root=root) or {}
        self.save()
