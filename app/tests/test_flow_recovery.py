"""flow/steps.py: the four abilities the old pipeline had and the flow did not (docs/current/55 流5).

Empty gripper before the run starts, a safe release after a failed place, bin counts kept across runs, and the
`bin_full` event. No arm and no network: a fake hardware service answers `state()`, `DryRun` stands in for the
arm, and every session lives in a temporary directory, so its counts file does too.
"""

import copy
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import bins as BN                   # noqa: E402
from flow import execute as EX                # noqa: E402
from flow import stages as ST                 # noqa: E402
from flow import steps as SP                  # noqa: E402
from flow.session import FlowSession          # noqa: E402

DESIGN = "bins_acrylic_v2_pair"
LOCATED = dict(objects=[
    dict(id=1, name="b1", kind="block", **{"class": "kitchen"}, centre_m=[0.0, 0.20], yaw_deg=5.0,
         size_m=[0.03] * 3, sigma_xy_m=0.005),
    dict(id=2, name="bin2", kind="bin", design=DESIGN, centre_m=[0.095, 0.14], yaw_deg=0.0,
         size_m=[0.084, 0.084, 0.042], sigma_xy_m=0.01),
])


class FakeService:
    """What flow/steps.py reads from the hardware service: the readback and what it says about itself."""
    url = "http://fake"

    def __init__(self, start6):
        self.pose = [float(v) for v in start6]

    def state(self):
        return dict(t=0.0, readback_deg=list(self.pose), moving=False, lease="fake", grip=None)

    def info(self):
        return dict(kind="simulation", motion=dict(kind="simulation", speed_deg_s=dict(min=3, max=40)))


class Recorder(EX.DryRun):
    """A dry run that keeps every target it was sent, in order."""

    def __init__(self, start6):
        super().__init__(start6)
        self.calls = []

    def move(self, cmd5, speed_deg_s=None, settle=None):
        self.calls.append(("move", [round(float(v), 3) for v in cmd5]))
        return super().move(cmd5, speed_deg_s=speed_deg_s, settle=settle)

    def gripper(self, action, j6, preclose_j6=None, speed_deg_s=None):
        self.calls.append(("gripper", action))
        return super().gripper(action, j6, preclose_j6=preclose_j6, speed_deg_s=speed_deg_s)


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sess = FlowSession(Path(self.tmp.name) / "s")
        self.sess.save("located.json", copy.deepcopy(LOCATED))
        ST.build_map(self.sess)

    def ctx(self, sess=None, **kw):
        scene = copy.deepcopy(LOCATED)
        return SP.Context(sess or self.sess, block=dict(scene["objects"][0]), scene=scene, first_scene=scene, **kw)

    # ---- 1. empty gripper before anything moves ------------------------------------------------------
    def test_a_run_refuses_to_start_holding_a_block(self):
        held = FakeService(list(ST.OBSERVE) + [129.0])       # arm_limits.json: 100 <= J6 < 131 is holding
        with self.assertRaises(RuntimeError) as caught:
            SP.require_empty_gripper(SP.Context(self.sess, really=True, hw=held))
        self.assertIn("夹爪里还夹着东西", str(caught.exception))
        self.assertIn("129", str(caught.exception))
        self.assertEqual(SP.require_empty_gripper(SP.Context(self.sess, really=True, hw=FakeService(list(ST.OBSERVE) + [30.0]))), 30.0)
        self.assertIsNone(SP.require_empty_gripper(self.ctx()))      # a dry run asks nobody

    def test_the_scan_refuses_to_start_holding_a_block(self):
        """开工前：扫描第一步就查，夹着块扫出来的场景会漏掉那块（console_grasp.require_empty_gripper 的同一条）。"""
        ctx = SP.Context(self.sess, really=True, hw=FakeService(list(ST.OBSERVE) + [125.0]), sink=lambda e, **f: None)
        with self.assertRaises(RuntimeError) as caught:
            SP.scan(ctx)
        self.assertIn("夹爪里还夹着东西", str(caught.exception))
        self.assertEqual(list(self.sess.path.glob("scan_*")), [])

    # ---- 2. a safe release after a failed place ------------------------------------------------------
    def plan(self, to):
        p = ST.plan(self.sess, dict(pick="b1", to=to))
        self.assertTrue(p["ok"], p["reasons"])
        FlowSession(self.sess.path / "blocks" / "b1").save("plan.json", p)
        return p

    def test_a_low_tip_opens_where_the_place_stopped(self):
        p = self.plan({"bin": "bin2"})
        low = next(s for s in p["steps"] if s["name"] == "lower")["command"]   # already down at the target
        arm = Recorder(low[:5] + [low[5]])
        ctx = self.ctx(really=True, backend=lambda: arm)
        out = SP.release_safely(ctx)
        self.assertEqual(out.result, "done", out.summary)
        self.assertEqual(arm.calls, [("gripper", "open")], out.summary)     # 原地松手：没有再搬动
        self.assertIn("原地", out.summary)

    def test_a_high_tip_goes_back_over_the_grasp_before_opening(self):
        p = self.plan({"bin": "bin2"})
        hover = next(s for s in p["steps"] if s["plan"] == "pick")["command"][:5]
        start = list(p["task"].get("start") or ST.OBSERVE)
        arm = Recorder(list(ST.OBSERVE) + [float(p["task"].get("start_j6", 30))])   # up in the air, holding
        ctx = self.ctx(really=True, backend=lambda: arm)
        out = SP.release_safely(ctx)
        self.assertEqual(out.result, "done", out.summary)
        self.assertEqual([c[0] for c in arm.calls], ["move", "gripper", "move"])
        self.assertEqual([round(float(v), 3) for v in hover], arm.calls[0][1])
        self.assertEqual(arm.calls[1], ("gripper", "open"))
        self.assertEqual([round(float(v), 3) for v in start], arm.calls[2][1])
        self.assertIn("放回抓取位置", out.summary)

    # ---- 3. bin counts across runs -------------------------------------------------------------------
    def test_a_bin_count_survives_a_new_run(self):
        p = self.plan({"bin": "bin2"})
        arm = EX.DryRun(list(ST.OBSERVE) + [30])                   # 后端空跑，但计划一步一步真的走一遍
        first = self.ctx(really=True, backend=lambda: arm)
        first.block["to"] = p["task"]["to"]
        self.assertEqual(SP.grasp(first).result, "done", "抓取空跑失败")
        out = SP.place(first)                                      # 走一遍放置（后端是空跑，真的“放了”）
        self.assertEqual(out.result, "done", out.summary)
        self.assertEqual(BN.counts(DESIGN, root=Path(self.tmp.name)), {"bin2": 1}, "place 没把这一块记进桶计数")
        BN.add(DESIGN, "bin2", 3, root=Path(self.tmp.name))        # three more in an earlier run: the bin is full

        second = FlowSession(Path(self.tmp.name) / "s2")           # a new run: nothing of the first is in memory
        again = SP.plan(self.ctx(sess=second, sink=lambda event, **fields: None))
        self.assertEqual(again.result, "no_destination", again.summary)
        self.assertIn("已满", again.summary)
        self.assertEqual(p["task"]["to"]["bin"], "bin2")

    def test_emptying_the_bins_starts_the_count_over(self):
        root = Path(self.tmp.name)
        BN.add(DESIGN, "bin2", 4, root=root)
        self.assertEqual(BN.counts(DESIGN, root=root), {"bin2": 4})
        BN.forget(DESIGN, root=root)
        self.assertIsNone(BN.counts(DESIGN, root=root))

    # ---- 4. the bin_full event -----------------------------------------------------------------------
    def test_a_full_bin_is_announced(self):
        BN.add(DESIGN, "bin2", 4, root=Path(self.tmp.name))         # config/sorting.json: capacity is 4
        events = []
        out = SP.plan(self.ctx(sink=lambda event, **fields: events.append(dict(event=event, **fields))))
        self.assertEqual(out.result, "no_destination")
        full = [e for e in events if e["event"] == "bin_full"]
        self.assertEqual(len(full), 1, events)
        self.assertEqual((full[0]["bin"], full[0]["count"], full[0]["category"], full[0]["by"]),
                         ("bin2", 4, "kitchen", "flow"))


if __name__ == "__main__":
    unittest.main()
