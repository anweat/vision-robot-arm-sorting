"""How many blocks each bin has been given, kept across runs (docs/current/55 流5).

Moved from `pipeline/run.py` (`saved_counts` / `save_counts` / `forget_counts`). The scan alone is no count:
blocks stacked in a bin hide one another, and a bin's own floor sticker has been taken for a block (2026-11-06,
real arm, bin 3). A count kept here therefore wins over what a scan sees, and a bin that filled up in an earlier
run is still refused after the flow is restarted.

The file sits next to the run folders -- `data/flow/bin_counts.json` for the real flow, and whatever folder a
session was made under (a test's temporary directory stays inside it). It is one flat map,
`"<design>/<bin name>": <blocks>`; `forget` drops a design's entries (the bins were emptied). Standard library
only, and nothing here touches the arm.
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
COUNT_DIR = ROOT / "data" / "flow"


def key(design: str | None, name: str) -> str:
    """One bin's entry: the design keeps two designs' `bin2` apart."""
    return f"{design or '-'}/{name}"


def _file(root: Path | None) -> Path:
    return (Path(root) if root is not None else COUNT_DIR) / "bin_counts.json"


def _read(root: Path | None) -> dict:
    try:
        state = json.loads(_file(root).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return state if isinstance(state, dict) else {}


def _write(root: Path | None, state: dict) -> None:
    path = _file(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(state, ensure_ascii=False, indent=1, sort_keys=True) + "\n", encoding="utf-8")


def counts(design: str | None, names=None, root: Path | None = None) -> dict[str, int] | None:
    """{bin name: blocks it was given}, or None when this design has no count yet (no run, or the bins were
    emptied). `names`: only these bins, the ones the current scene has."""
    prefix = f"{design or '-'}/"
    out = {}
    for k, v in _read(root).items():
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


def add(design: str | None, name: str, blocks: int = 1, root: Path | None = None) -> int:
    """`blocks` more went into this bin: its count from now on."""
    state = _read(root)
    n = int(state.get(key(design, name)) or 0) + int(blocks)
    state[key(design, name)] = n
    _write(root, state)
    return n


def forget(design: str | None, root: Path | None = None) -> None:
    """The bins of this design are empty: the count starts again from what the next scan sees."""
    prefix = f"{design or '-'}/"
    _write(root, {k: v for k, v in _read(root).items() if not k.startswith(prefix)})
