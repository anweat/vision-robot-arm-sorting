"""Block outlines in an orthophoto. Moved to src/perception/cubes.py (2026-12-10); this name goes with the old pipeline."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "app" / "src"))
from perception import cubes  # noqa: E402

sys.modules[__name__] = cubes
