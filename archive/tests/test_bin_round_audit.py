"""Acceptance must reject unexecuted rounds and blocks displaced after their own case."""
import copy
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('bin_round_audit', Path(__file__).parents[1] / 'tools/bin_round_audit.py')
M = importlib.util.module_from_spec(spec)
spec.loader.exec_module(M)


class RoundAuditTest(unittest.TestCase):
    def setUp(self):
        self.report = dict(cases=[dict(executed=True, ok=True) for _ in range(4)])
        self.world = dict(props=[dict(id='p2', number=2), dict(id='p3', number=3)],
                          blocks=[dict(id=str(i), category=c, inside=f'p{n}') for i, (c, n) in enumerate(M.EXPECTED.items())],
                          **{k: dict(count=0) for k in ('contacts', 'block_contacts', 'platform_contacts')})

    def test_complete_round(self):
        self.assertTrue(M.audit(self.report, self.world)['strict_no_contact_pass'])

    def test_previously_correct_block_displaced(self):
        self.world['blocks'][0]['inside'] = None
        self.assertFalse(M.audit(self.report, self.world)['all_four_final_correct'])

    def test_zero_contacts_do_not_pass_unexecuted_round(self):
        self.report['cases'][0]['executed'] = False
        self.assertFalse(M.audit(self.report, self.world)['strict_no_contact_pass'])

    def test_incomplete_counter_or_duplicate_category_cannot_pass(self):
        for counter in (None, {}, dict(count=True), dict(count=1)):
            world = copy.deepcopy(self.world)
            world['contacts'] = counter
            self.assertFalse(M.audit(self.report, world)['strict_no_contact_pass'])
        self.world['blocks'][0]['category'] = self.world['blocks'][1]['category']
        self.assertFalse(M.audit(self.report, self.world)['all_four_final_correct'])
