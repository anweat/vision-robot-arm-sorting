"""The bins of a design and where they stand. Moved to src/perception/bins.py (2026-12-10); this name goes with the old pipeline."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "app" / "src"))
from perception import bins  # noqa: E402

sys.modules[__name__] = bins
