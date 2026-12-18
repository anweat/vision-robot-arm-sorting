"""flow.steps: an empty grip must not be carried to the bin.

2026-12-11: a manual plan -> grasp -> check -> place put air into a bin after the grip had closed on nothing
(the block had been moved after the scan). `check` now leaves its result on the block and `place` refuses.
"""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import stages as ST  # noqa: E402
from flow import steps as S  # noqa: E402
from flow.session import FlowSession  # noqa: E402

LOCATED = dict(objects=[
    dict(id=1, name="b1", kind="block", **{"class": "kitchen"}, centre_m=[0.0, 0.20], yaw_deg=5.0,
         size_m=[0.03] * 3, sigma_xy_m=0.005),
    dict(id=2, name="b2", kind="block", **{"class": "other"}, centre_m=[0.07, 0.24], yaw_deg=0.0,
         size_m=[0.03] * 3, sigma_xy_m=0.005),
    dict(id=3, name="bin2", kind="bin", **{"class": "kitchen"}, design="bins_acrylic_v2_pair",
         centre_m=[0.095, 0.14], yaw_deg=0.0, size_m=[0.084, 0.084, 0.042], sigma_xy_m=0.01),
])


class GripGuardTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sess = FlowSession(Path(self.tmp.name) / "s")
        self.sess.save("located.json", LOCATED)
        ST.build_map(self.sess)
        self.bs = FlowSession(self.sess.path / "blocks" / "b1")
        p = ST.plan(self.bs, dict(pick="b1", to={"bin": "bin2"}), cmap=self.sess.file("collision_map.json"))
        self.assertTrue(p["ok"], p["reasons"])

    def tearDown(self):
        self.tmp.cleanup()

    def grasp_log(self, result):
        """What stages.execute writes to grasp.json for a grip."""
        return dict(ok=True, done=6, rows=[
            dict(kind="move", name="descend slow", readback=[90, 105, 5, 6, 92, 90]),
            dict(kind="gripper", name="grip", action="grip", command=[90, 105, 5, 6, 92, 133],
                 readback=[90, 105, 5, 6, 92, 132], grip_result=result),
            dict(kind="move", name="lift", readback=[90, 105, 5, 6, 92, 132]),
        ])

    def ctx(self):
        return S.Context(sess=self.sess, block={"name": "b1", "bin": "bin2"}, scene=LOCATED)

    def test_an_empty_grip_is_not_carried_to_the_bin(self):
        self.bs.save("grasp.json", self.grasp_log("empty"))
        ctx = self.ctx()
        self.assertEqual(S.check(ctx).result, "empty")
        self.assertEqual(ctx.block["grip"], "empty")
        out = S.place(ctx)
        self.assertEqual(out.result, "rejected")
        self.assertIn("empty", out.summary)
        self.assertFalse(self.bs.file("execution.jsonl").exists(), "nothing may move after an empty grip")

    def test_a_slipped_grip_is_not_carried_either(self):
        log = self.grasp_log("holding")
        log["rows"][-1]["readback"] = [90, 105, 5, 6, 92, 136]        # J6 closed 4 deg during the lift
        self.bs.save("grasp.json", log)
        ctx = self.ctx()
        self.assertEqual(S.check(ctx).result, "slipped")
        self.assertEqual(S.place(ctx).result, "rejected")

    def test_a_holding_grip_is_carried(self):
        self.bs.save("grasp.json", self.grasp_log("holding"))
        ctx = self.ctx()
        self.assertEqual(S.check(ctx).result, "holding")
        self.assertEqual(ctx.block["grip"], "holding")
        out = S.place(ctx)
        self.assertEqual(out.result, "done")
        self.assertTrue(self.bs.file("execution.jsonl").exists())

    def test_a_new_grasp_clears_the_old_result(self):
        self.bs.save("grasp.json", self.grasp_log("empty"))
        ctx = self.ctx()
        S.check(ctx)
        self.assertEqual(ctx.block["grip"], "empty")
        ctx.really = False
        S.grasp(ctx)                      # dry run: nothing moves, but the old verdict must not linger
        self.assertIsNone(ctx.block["grip"])


if __name__ == "__main__":
    unittest.main()
