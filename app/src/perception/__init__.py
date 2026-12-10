"""Pictures and readbacks in, positions out: what stands on the table and where. No network, no arm, no environment
variables; src/solve is the entry point (docs/current/54 section 3.6).

    scan.py      the views placed against the printed map; orthophotos
    cubes.py     square outlines in an orthophoto
    blocks.py    the blocks of a scan: outlines, detector votes, silhouette fits -> position, yaw, class
    bins.py      the bins of a design, found by their codes or at their planned places
    stack.py     blocks standing on blocks, and the views that tell how high a block stands
    paths.py     may the arm go from one pose to another, for observing (platform, table, bins)
    look.py      the pose that shows one block whole
"""
import sys
from pathlib import Path

for _sub in ("spatial", "vision"):
    _p = str(Path(__file__).resolve().parents[1] / _sub)
    if _p not in sys.path:
        sys.path.insert(0, _p)
