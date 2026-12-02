"""SP1 clocks reconcile at the controller, backend, and continuous-run boundary."""
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch, Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'src/teleop'))
from core import Controller, SimArm
from server import App
from flow import stages as ST
from flow.session import FlowSession
from test_motion_runs import steps


class TimingTest(unittest.TestCase):
    def test_motion_response_keeps_app_camera_and_localization_after_the_move(self):
        for path, method in [('/api/jog', 'jog'), ('/api/goto', 'goto'),
                             ('/api/pose/execute', 'move_to_pose'), ('/api/gripper', 'gripper')]:
            with self.subTest(path=path):
                app = App.__new__(App)
                app.control = Mock()
                getattr(app.control, method).return_value = dict(motion_timing=dict(segments=[]))
                def after():
                    self.assertEqual(getattr(app.control, method).call_count, 1)
                    return dict(camera={'fresh': True}, localization={'sequence': 3}, samples=4)
                app.status = after
                result = app.action(path, dict(owner='test'))
                self.assertEqual(result['samples'], 4)
                self.assertEqual(result['localization']['sequence'], 3)
                self.assertEqual(result['motion_timing']['segments'], [])

    def test_real_controller_spans_include_every_segment_and_no_double_count(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = Controller(tmp, SimArm())
            with patch('core.time.sleep', return_value=None):
                result = c.trajectory('timing', [[90, 115, 5, 5, None, None], [90, 120, 5, 5, None, None]])
            t = result['motion_timing']
            self.assertEqual(len(t['segments']), result['trajectory']['segments'])
            self.assertEqual({s['waypoint'] for s in t['segments']}, {0, 1})
            self.assertEqual({s['speed_deg_s'] for s in t['segments']}, {20.})
            total = t['other_s'] + sum(s[k] for s in t['segments'] for k in ('send_s', 'wait_s', 'readback_s'))
            self.assertAlmostEqual(total, t['total_s'], places=8)

    def test_speed_change_during_wait_does_not_relabel_the_previous_segment(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = Controller(tmp, SimArm())
            with patch('core.time.sleep', side_effect=lambda _: c.set_speed(30)):
                result = c.goto('timing', [90, 125, 5, 5, None, None])
            segments = result['motion_timing']['segments']
            self.assertGreater(len(segments), 1)
            self.assertEqual(segments[0]['speed_deg_s'], 20.)
            self.assertEqual(segments[1]['speed_deg_s'], 30.)

    def test_steps_and_continuous_reconcile_without_fake_controller_samples(self):
        for mode in ('steps', 'continuous'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                ss = steps()
                plan = dict(ok=True, task=dict(start=ss[0]['command'][:5]), steps=ss)
                out = ST.execute(FlowSession(tmp), plan, backend=ST.DryRun(ss[0]['command']),
                                 motion=mode, correct=False)
                self.assertTrue(out['ok'])
                metered = [r for r in out['rows'] if 'timing' in r]
                for row in metered:
                    t = row['timing']
                    parts = sum(t[k] for k in ('command_rpc_s', 'readback_rpc_s', 'other_s'))
                    self.assertAlmostEqual(parts, t['total_s'], delta=2e-6)
                    self.assertIsNone(t['controller'])
                    self.assertIsNone(t['speed_deg_s'])
                    self.assertEqual(row['seconds'], t['total_s'])
                if mode == 'continuous':
                    self.assertLess(len(metered), len(ss))
                    self.assertTrue(all('timing_run' in r for r in out['rows'] if 'timing' not in r))
                events = [json.loads(s) for s in Path(tmp, 'flow.jsonl').read_text(encoding='utf-8').splitlines()]
                self.assertEqual(events[-1]['phase'], 'execute')
                self.assertTrue(events[-1]['ok'])

    def test_failed_stage_is_timed_and_does_not_become_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(RuntimeError):
                ST.execute(FlowSession(tmp), dict(ok=False, reasons=['rejected']))
            event = json.loads(Path(tmp, 'flow.jsonl').read_text(encoding='utf-8'))
            self.assertFalse(event['ok'])
            self.assertGreaterEqual(event['seconds'], 0)

    def test_failed_backend_call_is_logged_and_the_exception_is_preserved(self):
        def fail(previous, command):
            raise RuntimeError('simulated transport failure')
        with tempfile.TemporaryDirectory() as tmp:
            ss = steps()
            plan = dict(ok=True, task=dict(start=ss[0]['command'][:5]), steps=ss)
            with self.assertRaisesRegex(RuntimeError, 'transport failure'):
                ST.execute(FlowSession(tmp), plan, backend=ST.DryRun(ss[0]['command'], tracking=fail))
            rows = [json.loads(s) for s in Path(tmp, 'execution.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual(rows[-2]['event'], 'execution_fault')
            self.assertGreaterEqual(rows[-2]['timing']['command_rpc_s'], 0)
            self.assertFalse(rows[-1]['ok'])


if __name__ == '__main__':
    unittest.main()
