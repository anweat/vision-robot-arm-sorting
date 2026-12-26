"""SP1 clocks: the controller's own segments, and the timing the flow logs (the board's, doc 55 流4)."""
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
from flow import execute as EX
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

    def test_a_dance_move_reads_back_only_where_it_stops_and_still_notices_resistance(self):
        class Arm(SimArm):
            reads, stuck = 0, False

            def read(self):
                self.reads += 1
                pose = super().read()
                return [pose[0], 105, *pose[2:]] if self.stuck else pose

        def move(stuck, **kw):
            with tempfile.TemporaryDirectory() as tmp, patch('core.time.sleep', return_value=None):
                arm = Arm()
                c = Controller(tmp, arm)
                arm.reads, arm.stuck = 0, stuck
                return arm, c.trajectory('dance', [[90, 60, 5, 5, None, None]], **kw)
        arm, every = move(False)
        segments = every['motion_timing']['segments']
        self.assertEqual(arm.reads, 1 + len(segments))                       # the start, then every segment
        arm, ends = move(False, readback_at_stops=True)
        self.assertEqual(arm.reads, 2)                                       # the start, then the pose reached
        self.assertEqual(len(ends['motion_timing']['segments']), len(segments))
        self.assertEqual(ends['pose'][1], 60)
        with self.assertRaisesRegex(Exception, '遇到阻力'):
            move(True, readback_at_stops=True)

    def test_speed_change_during_wait_does_not_relabel_the_previous_segment(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = Controller(tmp, SimArm())
            with patch('core.time.sleep', side_effect=lambda _: c.set_speed(30)):
                result = c.goto('timing', [90, 125, 5, 5, None, None])
            segments = result['motion_timing']['segments']
            self.assertGreater(len(segments), 1)
            self.assertEqual(segments[0]['speed_deg_s'], 20.)
            self.assertEqual(segments[1]['speed_deg_s'], 30.)

    def test_steps_and_continuous_log_the_boards_timing_and_no_fake_samples(self):
        class Timed(EX.DryRun):
            """motion/run answers with its own timing (hardware/motion.py `Job.timing`); the flow copies that
            instead of timing the RPCs itself."""

            def move(self, cmd5, speed_deg_s=None, settle=None):
                return dict(super().move(cmd5, speed_deg_s=speed_deg_s, settle=settle),
                            timing=dict(total_s=0.25, segment_count=1))

            def trajectory(self, waypoints, stops=(), speed_deg_s=None, settle=None):
                return dict(super().trajectory(waypoints, stops, speed_deg_s=speed_deg_s, settle=settle),
                            timing=dict(total_s=0.75, segment_count=len(waypoints)))

        for mode in ('steps', 'continuous'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                ss = steps()
                plan = dict(ok=True, task=dict(start=ss[0]['command'][:5]), steps=ss)
                out = EX.execute(FlowSession(tmp), plan, backend=Timed(ss[0]['command']),
                                 motion=mode, correct=False)
                self.assertTrue(out['ok'])
                metered = [r for r in out['rows'] if 'timing' in r]
                self.assertTrue(metered)
                for row in metered:
                    self.assertGreater(row['timing']['total_s'], 0)
                    self.assertNotIn('controller', row['timing'])                # no fake controller samples
                    if mode == 'steps':
                        self.assertEqual(row['seconds'], row['timing']['total_s'])   # the board's seconds, not a local clock
                if mode == 'continuous':
                    self.assertLess(len(metered), len(ss))                       # one submission, one timing
                    runs = [r for r in out['rows'] if 'run' in r]
                    self.assertTrue(runs)
                    self.assertTrue(all('timing_run' in r for r in runs))
                else:
                    self.assertEqual(len(metered), sum(1 for s in ss if s['kind'] == 'move'))
                events = [json.loads(s) for s in Path(tmp, 'flow.jsonl').read_text(encoding='utf-8').splitlines()]
                self.assertEqual(events[-1]['phase'], 'execute')
                self.assertTrue(events[-1]['ok'])

    def test_failed_stage_is_timed_and_does_not_become_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(RuntimeError):
                EX.execute(FlowSession(tmp), dict(ok=False, reasons=['rejected']))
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
                EX.execute(FlowSession(tmp), plan, backend=EX.DryRun(ss[0]['command'], tracking=fail))
            rows = [json.loads(s) for s in Path(tmp, 'execution.jsonl').read_text(encoding='utf-8').splitlines()]
            self.assertEqual(rows[-2]['event'], 'execution_fault')
            self.assertIn('transport failure', rows[-2]['reason'])
            self.assertFalse(rows[-2]['ok'])
            self.assertFalse(rows[-1]['ok'])


if __name__ == '__main__':
    unittest.main()
