"""Parameters in three layers (doc 55 参1): defaults → site → one run; a later layer wins.

Nothing here changes an existing file — wiring this into the computing code is 参2.

    p = Params(defaults=["app/config/execution.json"], site="app/config/site/lab.json",
               overrides={"execution.settle.tolerance_deg": 1.5})
    p["execution.settle.tolerance_deg"]                 # 1.5
    p.explain("execution.settle.tolerance_deg")         # value, layer, file, note, date
    p.all()                                             # every effective value
    p.hash()                                            # the same values → the same hash

A value may be bare (`1.5`) or carry its own reason (`{"value": 1.5, "note": "...", "date": "..."}`);
`explain` answers which layer a value came from, from which file, and on what grounds.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

META = frozenset({"value", "note", "date", "status"})   # a leaf that carries its reason
_MISSING = object()


def _is_leaf(v) -> bool:
    return isinstance(v, dict) and "value" in v and set(v) <= META


def _flatten(tree: dict, prefix: str = "") -> dict:
    """Nested dicts become dotted keys; a dict with `value` stays one leaf."""
    out = {}
    for key, v in tree.items():
        full = f"{prefix}{key}"
        if isinstance(v, dict) and not _is_leaf(v):
            out.update(_flatten(v, full + "."))
        else:
            out[full] = v
    return out


def _leaf(v) -> dict:
    if _is_leaf(v):
        return dict(value=v["value"], note=v.get("note"), date=v.get("date"), status=v.get("status"))
    return dict(value=v, note=None, date=None, status=None)


def _load(path) -> dict:
    with Path(path).open(encoding="utf-8") as f:
        return _flatten(json.load(f))


def _as_defaults(defaults) -> dict:
    """A dict of parameters, or a list of json files (each file's stem becomes its namespace)."""
    if isinstance(defaults, dict):
        return _flatten(defaults)
    out = {}
    for path in defaults:
        path = Path(path)
        for key, raw in _load(path).items():
            out[f"{path.stem}.{key}"] = raw
    return out


class Params:
    """The effective value of every parameter, with which layer and file it came from."""

    def __init__(self, defaults=(), site=None, overrides=None):
        self._rows: dict[str, dict] = {}
        self._apply("default", None, _as_defaults(defaults), check=False)
        if site is not None:
            self._apply("site", site, _load(site), check=False)
        if overrides:
            self._apply("run", None, dict(overrides), check=True)

    def _apply(self, layer: str, path, tree: dict, check: bool) -> None:
        for key, raw in tree.items():
            if check and key not in self._rows:
                raise KeyError(f"未知参数 {key!r}；先用 Params.all() 看有哪些参数名")
            row = _leaf(raw)
            row.update(key=key, layer=layer, file=str(path) if path is not None else None)
            self._rows[key] = row

    # ---- reading ----------------------------------------------------------------------------------------
    def get(self, key: str, default=_MISSING):
        if key in self._rows:
            return self._rows[key]["value"]
        if default is not _MISSING:
            return default
        raise KeyError(key)

    def __getitem__(self, key: str):
        return self.get(key)

    def __contains__(self, key: str) -> bool:
        return key in self._rows

    def keys(self):
        return self._rows.keys()

    def all(self) -> dict:
        """Every effective value, flat."""
        return {key: row["value"] for key, row in self._rows.items()}

    def explain(self, key: str) -> dict:
        """value, layer (default/site/run), file, note, date."""
        if key not in self._rows:
            raise KeyError(f"未知参数 {key!r}")
        return dict(self._rows[key])

    def explain_all(self) -> list[dict]:
        return [dict(row) for row in self._rows.values()]

    def by_layer(self) -> dict:
        """{layer: [key, ...]} — what each layer actually decided."""
        out: dict[str, list] = {}
        for key, row in self._rows.items():
            out.setdefault(row["layer"], []).append(key)
        return {name: sorted(keys) for name, keys in out.items()}

    def hash(self) -> str:
        """The same effective values give the same hash, whatever layer they came from."""
        blob = json.dumps(self.all(), sort_keys=True, ensure_ascii=False, default=str)
        return hashlib.sha256(blob.encode()).hexdigest()
