"""Search fallback must retain the same collision model and account for failed work."""
import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from flow import stages as ST
from flow.session import FlowSession
from planning import config as C, solver, tuning
from planning.collision_map import CollisionMap
from solve import pick_place as PK


class FinePitchRetryTest(unittest.TestCase):
    def result(self, ok, enabled=True, seconds=1):
        t = tuning.load(overrides={'search': {'fine_retry': {'enabled': enabled}}})
        return dict(ok=ok, task={'pick': 'a', 'to': {}}, steps=[], map={}, tuning=t.to_dict(), reasons=[] if ok else ['no place'],
                    timing={'pick_s': seconds, 'place_s': seconds * 2})

    def test_success_or_disabled_never_retries(self):
        for ok, enabled in [(True, True), (False, False)]:
            with self.subTest(ok=ok, enabled=enabled), tempfile.TemporaryDirectory() as tmp:
                first = self.result(ok, enabled)
                with patch.object(PK, 'once', return_value=first) as call:
                    self.assertIs(ST.plan(FlowSession(tmp), {'pick': 'a'}, cmap=CollisionMap.empty()), first)
                self.assertEqual(call.call_count, 1)

    def test_retry_changes_search_only_and_saves_both_attempts(self):
        for final_ok in [True, False]:
            with self.subTest(final_ok=final_ok), tempfile.TemporaryDirectory() as tmp:
                first, second = self.result(False), self.result(final_ok, seconds=3)
                task = {'pick': 'a', 'to': {'table_m': [.1, .25]},
                        'tuning': {'errors': {'arm_xy_m': .006}, 'execute': {'air': {'enabled': True}}}}
                original = copy.deepcopy(task)
                sess = FlowSession(tmp)
                with patch.object(PK, 'once', side_effect=[first, second]) as call:
                    out = ST.plan(sess, task, cmap=CollisionMap.empty())
                retry = call.call_args_list[1].args[1]
                self.assertEqual(task, original)
                self.assertEqual(retry['tuning']['errors'], task['tuning']['errors'])
                self.assertEqual(retry['tuning']['execute'], task['tuning']['execute'])
                self.assertEqual(retry['to'], task['to'])
                self.assertFalse(retry['tuning']['search']['fine_retry']['enabled'])
                self.assertEqual(out['timing'], {'pick_s': 4, 'place_s': 8})
                self.assertEqual([a['ok'] for a in out['planning_attempts']], [False, final_ok])
                self.assertEqual(sess.load('plan.normal.json')['timing']['pick_s'], 1)
                self.assertEqual(sess.load('plan.fine.json')['timing']['pick_s'], 3)
                events = [json.loads(s) for s in sess.file('flow.jsonl').read_text().splitlines()]
                self.assertEqual([e['event'] for e in events], ['plan', 'plan', 'phase_timing'])

    def test_scan_overrides_do_not_mutate_geometry(self):
        before = copy.deepcopy(C.G)
        t = tuning.load(overrides={'search': {'pitch_step_deg': 2, 'pitch_max_tried': 200}})
        scan = solver.pitch_scan(t)
        self.assertEqual(scan['step_deg'], 2)
        self.assertEqual(scan['max_tried'], 200)
        self.assertEqual(C.G, before)
        for key in set(scan) - {'step_deg', 'max_tried'}:
            self.assertEqual(scan[key], before['pitch_scan'][key])

    def test_invalid_scan_settings_are_rejected(self):
        for value in [True, 0, -1, float('nan'), float('inf')]:
            with self.subTest(step=value), self.assertRaises(ValueError):
                solver.pitch_scan(tuning.load(overrides={'search': {'pitch_step_deg': value}}))
        for value in [True, 0, 201, 3.5]:
            with self.subTest(limit=value), self.assertRaises(ValueError):
                solver.pitch_scan(tuning.load(overrides={'search': {'pitch_max_tried': value}}))


if __name__ == '__main__':
    unittest.main()
