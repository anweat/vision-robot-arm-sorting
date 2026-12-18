import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from flow import execute as EX, moves as M
from flow.session import FlowSession
from planning import gripper as G, planner as P, solver as V


class PrecisionCandidatesTest(unittest.TestCase):
    def test_slow_and_vertical_retreat_cannot_be_air(self):
        for name in ['descend slow','descend approach','back off vertical','lower']:
            self.assertFalse(M.is_air(dict(kind='move',name=name),['descend','back off','lower']))

    def test_policies_split_air_precision_and_slow(self):
        steps=[dict(kind='move',name=n,plan='pick') for n in
               ['transit','descend approach','descend slow','descend slow','lift']]
        groups=M.policy_runs(steps,list(range(5)),'continuous',False,['transit'],slow=True)
        self.assertEqual(groups,[[0],[1],[2,3],[4]])

    def test_slow_policy_uses_its_own_speed_and_nothing_sets_a_global_speed(self):
        """流4：/api/speed 没有了；每个动作自带 speed_deg_s，slow 用自己的设定，air 用板卡上限。"""
        from types import SimpleNamespace
        backend=SimpleNamespace(max_speed_deg_s=lambda: 40.0)
        self.assertEqual(EX._speed_deg_s('slow',backend,8,None),8)
        self.assertEqual(EX._speed_deg_s('air',backend,8,None),40)
        self.assertEqual(EX._speed_deg_s('precise',backend,8,None),EX.SPEED_DEG_S)
        self.assertEqual(EX._speed_deg_s('slow',backend,8,15),15)

    def test_vertical_waypoints_keep_open_pad_xy_and_checks_refuse_obstruction(self):
        from planning import checks as K
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as d:
            # A real solved pose, with only collision checks mocked to isolate interpolation geometry.
            q=V.solve_tcp([.02,.24,.04],140,92,G.delta_for_j6(118))
            self.assertIsNotNone(q)
            q=q+[92];w=Mock();w.tuning=Mock()
            check=Mock();check.ok=True
            with patch.object(K,'move_check',return_value=check),patch.object(P.RT,'table_allowance',return_value=0):
                path=P._vertical(w,q,G.delta_for_j6(118),.02)
            self.assertIsNotNone(path)
            start=G.pad_centre(q,G.delta_for_j6(118))
            for target in path[0]:
                at=G.pad_centre(target,G.delta_for_j6(118))
                self.assertLess(max(abs(at[i]-start[i]) for i in [0,1]),.0002)
            last=q
            for target in path[0]:
                midpoint=[(a+b)/2 for a,b in zip(last,target)]
                at=G.pad_centre(midpoint,G.delta_for_j6(118))
                self.assertLess(max(abs(at[i]-start[i]) for i in [0,1]),.0003)
                last=target
            check.ok=False
            with patch.object(K,'move_check',return_value=check),patch.object(P.RT,'table_allowance',return_value=0):
                self.assertIsNone(P._vertical(w,q,G.delta_for_j6(118),.02))


if __name__=='__main__':unittest.main()
