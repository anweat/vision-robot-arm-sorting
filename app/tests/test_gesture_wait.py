"""No hardware: the only fake endpoints are state and detect."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from flow import actions
from interact.gesture_wait import Reader, waiting


def state(**changes):
    return dict(dict(t=10, observed_at=9.9, moving=False, run=None, error=None,
                     readback_deg=[90, 60, 80, 40, 92, 30]), **changes)


def frame(seq, label="ok", conf=.95):
    return dict(stamp=10.1, seq=seq, results=[dict(label=label, conf=conf)])


class WaitTest(unittest.TestCase):
    def test_pose_and_readback(self):
        self.assertTrue(waiting(state()))
        for change in (dict(moving=True), dict(run="a"), dict(error="offline"), dict(observed_at=7),
                       dict(observed_at=11), dict(readback_deg=[90, 60]), dict(readback_deg=[90, 60, 80, 40, 0, None]),
                       dict(readback_deg=[90, 105, 5, 0, 92, 29]), dict(readback_deg=[float("nan")]*6)):
            with self.subTest(change=change):
                hw = Mock()
                hw.state.return_value = state(**change)
                self.assertIsNone(Reader(hw).read())
                hw.detect.assert_not_called()

    def test_movement_during_inference(self):
        hw = Mock()
        hw.state.side_effect = [state(), state(t=10.2, moving=True)]
        hw.detect.return_value = frame(1)
        self.assertIsNone(Reader(hw).read())
        hw.detect.assert_called_once_with("gesture", after=10)

    def run_frames(self, frames):
        hw = Mock()
        hw.state.side_effect = [state(), state(t=10.2)] * len(frames)
        hw.detect.side_effect = frames
        ctx = SimpleNamespace(hw=hw, really=True)
        with patch.object(actions, "POLL_S", 0):
            result = actions.wait_gesture(ctx, timeout_s=1)
        self.assertEqual(hw.detect.call_count, len(frames))
        return result.result

    def test_reset_on_invalid_or_wrong_frame(self):
        for bad in (frame(2), frame(3, "like"), frame(3, conf=.59), frame(3, conf=float("nan")),
                    dict(frame(3), stamp=10), dict(frame(3), results=[])):
            with self.subTest(bad=bad):
                self.assertEqual(self.run_frames([frame(1), frame(2), bad, frame(4), frame(5), frame(6)]), "matched")

    def test_failure_never_matches(self):
        self.assertEqual(self.run_frames([frame(1), frame(2), OSError("offline")]), "failed")

    def test_late_frame_does_not_start_sorting(self):
        hw = Mock()
        hw.state.side_effect = [state(), state(t=10.2)] * 3
        hw.detect.side_effect = [frame(i) for i in range(1, 4)]
        with patch.object(actions, "time") as clock:
            clock.monotonic.side_effect = [0]*8 + [2]
            self.assertEqual(actions.wait_gesture(SimpleNamespace(hw=hw, really=True), timeout_s=1).result, "timeout")

    def test_gateway_checks_again_before_execution(self):
        with patch.object(sys, "path", [str(Path(__file__).resolve().parents[1] / "src/web"), *sys.path]):
            from serve import State
        gateway = Mock(hardware="http://unused")
        with patch("hardware.client.Client") as client:
            client.return_value.state.return_value = state(moving=True)
            with self.assertRaises(ValueError):
                State.run_command(gateway, "start", None, "gesture")
            gateway.start_task.assert_not_called()
            State.run_command(gateway, "stop", None, "gesture")
            gateway.stop_all.assert_called_once()

    def test_sort_timeout_stops_before_pick(self):
        from flow.script import parse_text
        config = Path(__file__).resolve().parents[1] / "config/flows/gesture_sort.yaml"
        steps = parse_text(config.read_text("utf8"))["steps"]
        gate = next(s for s in steps if s.get("step") == "wait_gesture")
        self.assertIn("stop", gate["on_result"]["timeout"][0])

    def test_bridge_breaks_streak_on_leaving_pose(self):
        from interact import bridge
        gw = Mock()
        hw = Mock()
        hw.state.side_effect = [state(), state(t=10.2), state(moving=True)]
        hw.detect.return_value = frame(1)
        args = SimpleNamespace(label=None, hardware="http://unused", seconds=1)
        with patch.object(bridge, "time") as clock, patch.object(bridge, "say"), \
                patch("hardware.client.Client", return_value=hw):
            clock.monotonic.side_effect = [0] * 7 + [2]
            bridge.run_gesture(args, gw)
        self.assertEqual([c.args for c in gw.gesture.call_args_list], [("ok", .95), ("ok", 0.)])
        hw.detect.assert_called_once()
