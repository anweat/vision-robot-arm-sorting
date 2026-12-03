import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import grasp_stats as G
import timing_stats as T


class StatsTest(unittest.TestCase):
    def test_missing_evidence_is_unknown_not_zero_or_current_threshold_classification(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp, 'execution.jsonl')
            p.write_text(json.dumps(dict(event='step', plan='pick', name='grip', command=[0]*5+[133],
                                         readback=[0]*5+[129], seconds=1)), encoding='utf-8')
            r = G.analyze([p])
            self.assertEqual(r['grip']['attempts'], 1)
            self.assertIsNone(r['grip']['rate'])
            self.assertIsNone(r['pick_seconds'])
            self.assertIsNone(r['landing_error_mm'])
            self.assertIsNone(r['neighbour_contact']['rate'])

    def test_incomplete_pick_and_unverified_measurements_are_excluded(self):
        rows = [dict(event='step', plan='pick', name='to hover', seconds=2),
                dict(event='step', plan='pick', name='grip', seconds=1, grip_result='holding'),
                dict(event='step', plan='pick', name='lift', seconds=3),
                dict(event='start'),
                dict(event='step', plan='pick', name='grip', seconds=1, grip_result='not_closed')]
        measurements = [dict(verified=True, evidence='ruler.jpg', target_m=[0, 0], measured_m=[.003, .004], touched_neighbor=False),
                        dict(verified=False, target_m=[0, 0], measured_m=[1, 1], touched_neighbor=True)]
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp, 'execution.jsonl')
            p.write_text('\n'.join(map(json.dumps, rows)), encoding='utf-8')
            r = G.analyze([p], measurements)
            self.assertEqual(r['grip']['rate'], .5)
            self.assertEqual(r['pick_seconds']['median'], 6)
            self.assertEqual(r['incomplete_picks'], 1)
            self.assertEqual(r['landing_error_mm']['median'], 5)
            self.assertEqual(r['neighbour_contact']['touched'], 0)

    def test_timing_ignores_shared_rows_and_refuses_missing_or_bad_reconciliation(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp, 'execution.jsonl')
            rows = [dict(event='step', timing_run=[0,1], seconds=0),
                    dict(event='step', timing=dict(total_s=10, command_rpc_s=7, readback_rpc_s=1, other_s=2,
                                                   controller=None, resend_count=0))]
            p.write_text('\n'.join(map(json.dumps, rows)), encoding='utf-8')
            r = T.analyze([tmp]); self.assertTrue(r['reconciled'])
            self.assertIsNone(r['board_migration_decision'])
            rows[-1]['timing']['other_s'] = 20
            p.write_text('\n'.join(map(json.dumps, rows)), encoding='utf-8')
            self.assertFalse(T.analyze([tmp])['reconciled'])
            p.write_text(json.dumps(dict(event='step', seconds=10)), encoding='utf-8')
            r = T.analyze([tmp]); self.assertFalse(r['reconciled'])
            self.assertEqual(r['missing_timing_steps'], 1)

    def test_dry_run_holding_is_not_a_measured_grip(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp, 'execution.jsonl')
            rows = [dict(event='start', backend='dry-run'),
                    dict(event='step', plan='pick', name='grip', grip_result='holding')]
            p.write_text('\n'.join(map(json.dumps, rows)), encoding='utf-8')
            self.assertIsNone(G.analyze([p])['grip']['rate'])


if __name__ == '__main__':
    unittest.main()
