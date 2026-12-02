"""GR2/GR3/SP3: protocol and policy checks; no hardware conclusions."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch, Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'src/teleop'))
from core import Controller, SimArm, PlanRejected
from flow import stages as ST, moves as MV
from flow.session import FlowSession
from planning import gripper as G
from test_motion_runs import steps


class CountingArm(SimArm):
    def __init__(self):
        super().__init__()
        self.writes, self.reads = [], 0

    def write6(self, pose, duration_ms):
        self.writes.append(list(pose))
        return super().write6(pose, duration_ms)

    def read(self):
        self.reads += 1
        return super().read()


class PrecloseTest(unittest.TestCase):
    def test_two_commands_one_final_readback_and_no_preclose_settle(self):
        with tempfile.TemporaryDirectory() as tmp:
            arm=CountingArm();c=Controller(tmp, arm);arm.reads=0
            waits=[]
            with patch('core.time.sleep', side_effect=waits.append):
                r=c.gripper('a', 'grip', preclose_deg=125)
            self.assertEqual([q[5] for q in arm.writes], [125,133])
            self.assertEqual(arm.reads,2)  # initial state and final observation only
            self.assertTrue(all(q[:5]==arm.writes[0][:5] for q in arm.writes))
            self.assertLess(waits[0],waits[1])
            self.assertFalse(r['motion_timing']['segments'][0]['readback_checked'])
            self.assertEqual(r['grip']['preclose_deg'],125)

    def test_invalid_or_reverse_preclose_is_rejected_before_commands(self):
        for action,angle in [('open',125),('grip',True),('grip',134),('grip',-1),('grip',10)]:
            with self.subTest(action=action,angle=angle), tempfile.TemporaryDirectory() as tmp:
                arm=CountingArm();c=Controller(tmp,arm)
                with self.assertRaises((ValueError,PlanRejected)):c.gripper('a',action,preclose_deg=angle)
                self.assertEqual(arm.writes,[])

    def test_stop_between_commands_prevents_final_close(self):
        with tempfile.TemporaryDirectory() as tmp:
            arm=CountingArm();c=Controller(tmp,arm)
            with patch('core.time.sleep',side_effect=lambda _:c.stop()):
                with self.assertRaises(ValueError):c.gripper('a','grip',preclose_deg=125)
            self.assertEqual([q[5] for q in arm.writes],[125])

    def test_final_readback_still_checks_arm_joints(self):
        class Blocked(CountingArm):
            def read(self):
                q=super().read()
                if self.writes and self.writes[-1][5]==133:q[1]-=10
                return q
        with tempfile.TemporaryDirectory() as tmp:
            arm=Blocked();c=Controller(tmp,arm)
            with patch('core.time.sleep',return_value=None),self.assertRaises(ValueError):
                c.gripper('a','grip',preclose_deg=125)
            self.assertIsNone(c.grip)
            self.assertIn('servo 2',c.error)

    def test_unsupported_console_preflight_sends_no_plan_motion(self):
        backend=ST.Console.__new__(ST.Console)
        backend.cs=Mock();backend.cs.status.return_value={'motion_options':{}}
        backend.session=Mock();backend.original_speed=None
        backend.session.__exit__=Mock()
        backend.motion_timings=[]
        ss=steps();ss[3]['preclose_j6']=125
        plan=dict(ok=True,task=dict(start=ss[0]['command'][:5]),steps=ss)
        with tempfile.TemporaryDirectory() as tmp, self.assertRaisesRegex(RuntimeError,'no plan motion'):
            ST.execute(FlowSession(tmp),plan,backend=backend,correct=False)
        backend.session.pose.assert_not_called()
        backend.session.grip.assert_not_called()
        backend.session.__exit__.assert_called_once()


class OpeningTest(unittest.TestCase):
    def test_no_limiting_neighbour_is_null_in_standard_json(self):
        import json
        from planning.grasp import Grasp
        g=Grasp(140,92,[90]*5,[90]*5,G.OPENINGS[0],[0,0,0],.03,True,0,0,float('inf'))
        self.assertIsNone(g.to_dict()['room_mm'])
        json.dumps(g.to_dict(),allow_nan=False)

    def test_openings_are_ordered_and_never_narrower_than_block_plus_eight_mm(self):
        openings=G.grasp_openings(.03,dict(enabled=True))
        self.assertGreater(len(openings),len(G.OPENINGS))
        self.assertEqual([o.gap_m for o in openings],sorted([o.gap_m for o in openings],reverse=True))
        self.assertTrue(all(o.gap_m >= .038-1e-9 for o in openings))
        self.assertEqual(G.grasp_openings(.03,dict(enabled=False)),G.OPENINGS)
        with self.assertRaises(ValueError):G.grasp_openings(.03,dict(enabled=True,min_extra_gap_m=.007))

    def test_rounded_preclose_gap_and_invalid_settings(self):
        cmd=G.preclose_j6(.03,dict(enabled=True,extra_gap_m=.005),G.OPENINGS[0],133)
        gap=G.gg.gap_for_delta(G.delta_for_j6(cmd))
        self.assertGreaterEqual(gap,.034);self.assertLessEqual(gap,.036)
        for extra in (.003,.007,float('nan')):
            with self.assertRaises(ValueError):G.preclose_j6(.03,dict(enabled=True,extra_gap_m=extra),G.OPENINGS[0],133)

    def test_candidate_search_selects_the_widest_feasible_intermediate_opening(self):
        import planning
        from planning import grasp as GP
        from planning.collision_map import CollisionMap
        from types import SimpleNamespace
        w=planning.world(CollisionMap.empty(),overrides={'execute':{'grasp_openings':{'enabled':True}}})
        def one(world,target,base,pitch,roll,opening,closed,note):
            if opening.gap_m > .055+1e-9:return None
            return SimpleNamespace(opening=opening,aligned=True,tilt_deg=0,residual_deg=0,room_m=.01,pitch=pitch,j5=roll['j5'])
        with patch.object(GP,'_one',side_effect=one):
            candidates=GP.candidates(w,GP.Target(0,.26),limit=1)
        self.assertTrue(candidates)
        self.assertEqual(candidates[0].opening.j6,80)


class AirTest(unittest.TestCase):
    def test_only_adjacent_air_moves_are_joined_and_critical_moves_stay_precise(self):
        ss=steps();chosen=list(range(len(ss)));prefixes=['carry','back off','transit','descend','lower']
        runs=MV.policy_runs(ss,chosen,'steps',True,prefixes)
        self.assertIn([5,6],runs)
        self.assertIn([2],runs);self.assertIn([7],runs);self.assertIn([8],runs)
        self.assertFalse(MV.is_air(ss[2],prefixes));self.assertFalse(MV.is_air(ss[7],prefixes))

    def test_air_does_not_resend_and_descend_keeps_normal_correction(self):
        class Backend(ST.DryRun):
            def execution_policy(self,policy):pass
        ss=steps()
        plan=dict(ok=True,task=dict(start=ss[0]['command'][:5]),steps=ss,
                  tuning=dict(values=dict(execute=dict(air=dict(enabled=True,speed='max',step_prefixes=['carry','back off','transit'])))))
        def lag(previous,cmd):return [v-1.6 if i==1 else v for i,v in enumerate(cmd)]
        with tempfile.TemporaryDirectory() as tmp:
            out=ST.execute(FlowSession(tmp),plan,backend=Backend(ss[0]['command'],tracking=lag),correct=False)
        self.assertTrue(out['ok'])
        air=[r for r in out['rows'] if r['execution_policy']=='air']
        self.assertTrue(air)
        self.assertTrue(all(not r.get('settle') for r in air))
        self.assertTrue(any(r.get('settle') for r in out['rows'] if r['name']=='descend'))

    def test_speed_is_restored_on_close_but_manual_changes_are_preserved(self):
        for current,expected in [(40,True),(6,False)]:
            with self.subTest(current=current):
                c=ST.Console.__new__(ST.Console)
                c.original_speed=20;c.applied_speed=40;c.cs=Mock();c.session=Mock()
                c.cs.status.return_value={'speed':{'value':current}}
                c.session.__exit__=Mock()
                c.close()
                self.assertEqual(c.session._post.called,expected)
                c.session.__exit__.assert_called_once()


if __name__=='__main__':unittest.main()
