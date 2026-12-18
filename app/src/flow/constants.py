"""What `flow/stages.py` and `flow/execute.py` both need: the observation pose, the simulator console, and the
readback-correction settings. Kept here so `execute.py` does not import `stages.py` (doc 55 流4).
"""

from __future__ import annotations

OBSERVE = [90, 105, 5, 5, 92]
SIM_CONSOLE = "http://127.0.0.1:8770"


def settle_settings(overrides: dict | None = None) -> dict:
    """planning_tuning.json `execute` (readback correction), with overrides."""
    from planning import tuning as TU
    s = dict(TU.load().raw.get("execute", {}))
    s = {k: v for k, v in s.items() if not k.startswith("_")}
    s.update(overrides or {})
    return dict(dict(settle_deg=1.5, extra_deg=3.0, tries=2, joints=[1, 2, 3, 4, 5]), **s)
