"""Map registration and orthophotos of a scan. Moved to src/perception/scan.py (2026-12-10); this name goes with the old pipeline."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "app" / "src"))
from perception import scan  # noqa: E402

import os  # noqa: E402

scan.POSES = os.environ.get("ARM_SCENE_POSES", scan.POSES)
sys.modules[__name__] = scan
