"""How many blocks each bin has been given, kept across runs (docs/current/55 流5).

Moved from `pipeline/run.py` (`saved_counts` / `save_counts` / `forget_counts`). The scan alone is no count:
blocks stacked in a bin hide one another, and a bin's own floor sticker has been taken for a block (2026-11-06,
real arm, bin 3). A count kept here therefore wins over what a scan sees, and a bin that filled up in an earlier
run is still refused after the flow is restarted.

`data/flow/bin_counts.json` is one flat map, `"<design>/<bin name>": <blocks>`; `forget` drops a design's
entries (the bins were emptied). Standard library only, and nothing here touches the arm.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
COUNT_FILE = ROOT / "data" / "flow" / "bin_counts.json"


def key(design: str | None, name: str) -> str:
    """One bin's entry: the design keeps two designs' `bin2` apart."""
    return f"{design or '-'}/{name}"


def _read() -> dict:
    try:
        state = json.loads(COUNT_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return state if isinstance(state, dict) else {}


def _write(state: dict) -> None:
    COUNT_FILE.parent.mkdir(parents=True, exist_ok=True)
    COUNT_FILE.write_text(json.dumps(state, ensure_ascii=False, indent=1, sort_keys=True) + "\n", encoding="utf-8")


def counts(design: str | None, names=None) -> dict[str, int] | None:
    """{bin name: blocks it was given}, or None when this design has no count yet (no run, or the bins were
    emptied). `names`: only these bins, the ones the current scene has."""
    prefix = f"{design or '-'}/"
    out = {}
    for k, v in _read().items():
        if not k.startswith(prefix):
            continue
        name = k[len(prefix):]
        if names is not None and name not in set(names):
            continue
        try:
            out[name] = int(v)
        except (TypeError, ValueError):
            continue                        # a hand-edited file: that entry is no count
    return out or None


def add(design: str | None, name: str, blocks: int = 1) -> int:
    """`blocks` more went into this bin: its count from now on."""
    state = _read()
    n = int(state.get(key(design, name)) or 0) + int(blocks)
    state[key(design, name)] = n
    _write(state)
    return n


def forget(design: str | None) -> None:
    """The bins of this design are empty: the count starts again from what the next scan sees."""
    prefix = f"{design or '-'}/"
    _write({k: v for k, v in _read().items() if not k.startswith(prefix)})
