"""doc 55 流7: a segment's wait follows its own angle; the switch is off so the console keeps its timing."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "teleop"))

import core   # noqa: E402

START = [90, 105, 5, 5, 95, 30]
LIFT = [90, 119, 5, 5, 95, 30]        # J2 +14


class ScaledSegmentTest(unittest.TestCase):
    def test_a_short_hop_takes_its_own_angle(self):
        self.assertEqual(core.scaled_segment_ms(400, 2, 20), 120)     # 2 deg at 20 deg/s = 100 ms → the floor
        self.assertEqual(core.scaled_segment_ms(400, 8, 20), 400)     # the full segment
        self.assertEqual(core.scaled_segment_ms(1000, 14, 20), 700)   # 14 deg at 20 deg/s = 700 ms

    def test_never_longer_than_the_configured_segment(self):
        self.assertEqual(core.scaled_segment_ms(300, 30, 20), 300)

    def test_a_missing_speed_does_not_divide_by_zero(self):
        self.assertEqual(core.scaled_segment_ms(5000, 2, 0), 2000)


class ConfigEntryTest(unittest.TestCase):
    """doc 55 流7: motion.scale_segments in arm_limits.json is the switch; the shipped file keeps it off."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.original = core.safe_arm.DEFAULT_CONFIG
        self.source = json.loads(self.original.read_text())

    def tearDown(self):
        core.safe_arm.DEFAULT_CONFIG = self.original
        self.tmp.cleanup()

    def build(self, value):
        data = json.loads(json.dumps(self.source))
        data['motion']['scale_segments'] = value
        path = Path(self.tmp.name) / 'arm_limits.json'
        path.write_text(json.dumps(data), encoding='utf-8')
        core.safe_arm.DEFAULT_CONFIG = path
        return core.Controller(self.tmp.name, arm=core.SimArm(), hardware=False)

    def test_the_config_entry_turns_the_switch_on(self):
        control = self.build(True)
        try:
            self.assertTrue(control.scale_segments)
        finally:
            control.stop()

    def test_the_shipped_config_keeps_it_off(self):
        self.assertIs(self.source['motion']['scale_segments'], False)


class ControllerSwitchTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.control = core.Controller(self.tmp.name, arm=core.SimArm(), hardware=False)
        self.control.time_scale = 200        # the waits are divided by this; only the numbers are checked

    def tearDown(self):
        self.control.stop()
        self.tmp.cleanup()

    def run_goto(self):
        self.control.arm.pose = list(START)
        self.control.refresh()               # the controller's own pose must go back too, or goto refuses the start
        return self.control.goto("t", LIFT)["motion_timing"]["segments"]

    def test_the_switch_is_off_by_default(self):
        self.assertFalse(self.control.scale_segments)

    def test_a_lift_is_quicker_with_the_switch_on(self):
        off = self.run_goto()
        self.control.scale_segments = True
        on = self.run_goto()
        self.assertLess(sum(s["segment_ms"] for s in on), sum(s["segment_ms"] for s in off))
        self.assertEqual(sum(s["segment_ms"] for s in on), 700)      # 8 deg + 6 deg at 20 deg/s
        self.assertEqual(len(on), len(off))                          # the same segments and readbacks

    def test_the_settle_wait_is_not_shortened(self):
        off = self.run_goto()
        self.control.scale_segments = True
        on = self.run_goto()
        self.assertEqual([s["settle_ms"] for s in on], [s["settle_ms"] for s in off])


if __name__ == "__main__":
    unittest.main()
