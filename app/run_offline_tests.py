"""本机离线跑规划层测试：先把控制台地址钉死到死端口，绝不碰硬件。"""

import sys
import unittest
from pathlib import Path

ROOT = Path(r"D:\zuoye\robot-arm-pr5\app")
sys.path.insert(0, str(ROOT / "src" / "tools"))

import console_step as CS  # noqa: E402

CS.BASE = "http://127.0.0.1:9"

pattern = sys.argv[1] if len(sys.argv) > 1 else "test_motion_planning.py"
if pattern == "all":
    pattern = "test_*.py"

sys.path.insert(0, str(ROOT))
suite = unittest.TestLoader().discover(str(ROOT / "tests"), pattern=pattern)
result = unittest.TextTestRunner(verbosity=1).run(suite)
print(f"\nran={result.testsRun} fail={len(result.failures)} err={len(result.errors)}")
sys.exit(0 if result.wasSuccessful() else 1)
