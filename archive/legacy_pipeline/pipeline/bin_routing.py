"""Category to bin. Moved to src/perception/bin_routing.py (2026-12-10); this name goes with the old pipeline."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "app" / "src"))
from perception import bin_routing  # noqa: E402

sys.modules[__name__] = bin_routing
