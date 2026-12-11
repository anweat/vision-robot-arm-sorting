import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import convergence_audit as A


class AuditTest(unittest.TestCase):
    def test_completed_is_not_zero_contact_and_unknown_is_not_zero(self):
        cases=[dict(case='clear',planned=True,executed=True,ok=True,truth=dict(contacts=0,block_contacts=0,platform_contacts=0)),
               dict(case='contact',planned=True,executed=True,ok=True,truth=dict(contacts=0,block_contacts=1,platform_contacts=0)),
               dict(case='missing',planned=True,executed=True,ok=True,truth=dict(contacts=0)),
               dict(case='unplanned',planned=False,ok=False,reasons=['no IK'])]
        with tempfile.TemporaryDirectory() as tmp:
            Path(tmp,'report.json').write_text(json.dumps(dict(scenario='test',cases=cases)),encoding='utf-8')
            r=A.audit([tmp])['runs'][0]
        self.assertFalse(r['strict_no_contact_pass'])
        self.assertEqual([c['strict_no_contact_pass'] for c in r['cases']],[True,False,False,False])
        self.assertIsNone(r['cases'][3]['contacts']['block_contacts'])
