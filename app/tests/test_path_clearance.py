"""workspace.path_clearance on arrays against the point-by-point clearance it stands for."""
import random
import sys
import unittest
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
for sub in ("adapters", "spatial", "teleop"):
    sys.path.insert(0, str(APP / "src" / sub))

import safe_arm                                     # noqa: E402
import workspace as W                               # noqa: E402
from motion_policy import runtime_config            # noqa: E402


class PathClearance(unittest.TestCase):
    def test_same_as_point_by_point(self):
        base = safe_arm.load_config(safe_arm.DEFAULT_CONFIG)
        rng = random.Random(20261210)
        square = W.load_keep_out(base)
        self.assertEqual(square["platform_shape"], "rounded_square")
        worst, inside = 0.0, 0
        for ko in (square, dict(square, platform_shape="cylinder"), W.load_keep_out(runtime_config(base))):
            for _ in range(200):
                a = [rng.uniform(0, 180), rng.uniform(0, 180), rng.uniform(-10, 180), rng.uniform(-10, 180)]
                b = [v + rng.uniform(-6, 6) for v in a]
                slow = min(W.clearance([p + (q - p) * i / 30 for p, q in zip(a, b)], ko) for i in range(31))
                worst = max(worst, abs(W.path_clearance(a, b, ko) - slow))
                inside += slow < 0
        self.assertLess(worst, 1e-12)
        self.assertGreater(inside, 50)              # both sides of the limit were compared
        self.assertLess(inside, 350)


if __name__ == "__main__":
    unittest.main()
