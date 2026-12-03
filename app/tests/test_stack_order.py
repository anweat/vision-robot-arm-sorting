import copy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from flow import script as F, steps as SP, stack_order as S, orchestrator as O
from flow.session import FlowSession
from planning import planner as P, config as C


def block(name,x=.02,y=.24):
    return dict(id=int(name[1:]),name=name,kind='block',centre_m=[x,y],size_m=[.03]*3,yaw_deg=0.)


class StackOrderTest(unittest.TestCase):
    def test_read_only_or_reordered_loop_is_rejected(self):
        for actions in [[dict(step='plan',**{'with':dict(to='stack',on='top')})],
                        [dict(step=n) for n in ['plan','place','grasp','check']]]:
            script=dict(steps=[dict(for_each='blocks',order='stack_plan',do=actions)])
            self.assertFalse(F.check(script)['ok'])
        for malformed in [dict(a=1),None,1]:
            self.assertFalse(F.check(dict(steps=[dict(for_each='blocks',order='stack_plan',do=malformed)]))['ok'])

    def test_existing_stack_body_accepts_opt_in_but_scan_in_loop_does_not(self):
        path=Path(__file__).resolve().parents[1]/'config/flows/stack.yaml'
        script=O.load_script(path);loop=next(a for a in script['steps'] if 'for_each' in a)
        loop['order']='stack_plan'
        self.assertTrue(F.check(script)['ok'])
        loop['do'].append(dict(step='scan'))
        self.assertFalse(F.check(script)['ok'])

    def test_runner_rejects_invalid_stack_loop_before_even_scanning(self):
        with tempfile.TemporaryDirectory() as d:
            script=dict(steps=[dict(for_each='blocks',order='stack_plan',do=[dict(step='plan')])])
            with patch.object(SP,'plan') as plan:
                out=O.Runner(SP.Context(FlowSession(d)),script).run()
            self.assertEqual(out['state'],'stopped')
            self.assertIn('校验失败',out['reason'])
            plan.assert_not_called()

    def test_feasible_candidate_is_selected_before_nearer_blocked_one(self):
        with tempfile.TemporaryDirectory() as d:
            scene=dict(objects=[block('b1'),block('b2',.01,.20),block('b3',.02,.21)])
            ctx=SP.Context(FlowSession(d),scene=scene,first_scene=scene,tower=['b1'])
            def plan(probe,**kwargs):
                self.assertEqual(probe.block['_stack_tuning']['search']['grasp_tiers'],['full'])
                return SP.Outcome('ok' if probe.block['name']=='b3' else 'rejected')
            with patch.object(SP,'plan',side_effect=plan):
                selected=next(S.blocks(ctx,3))
            self.assertEqual(selected['name'],'b3')
            self.assertEqual(ctx.tower,['b1'])

    def test_failed_buffer_never_advances_to_another_pick(self):
        with tempfile.TemporaryDirectory() as d:
            scene=dict(objects=[block(f'b{i}',y=.20+i*.01) for i in range(1,4)])
            ctx=SP.Context(FlowSession(d),scene=scene,first_scene=scene,tower=['b1','b2'])
            def plan(probe,to,**kwargs):
                if to=='table':
                    probe.block['to']={'table_m':[-.1,.2]}
                    return SP.Outcome('ok')
                return SP.Outcome('rejected')
            with patch.object(SP,'plan',side_effect=plan):
                candidates=S.blocks(ctx,4)
                target=next(candidates);self.assertEqual(target['name'],'b2')
                ctx.block=dict(target)  # no successful place marker
                with self.assertRaises(S.StackBlocked):next(candidates)

    def test_clearings_are_bounded_and_only_tower_tops_are_used(self):
        with tempfile.TemporaryDirectory() as d:
            scene=dict(objects=[block(f'b{i}',y=.20+i*.01) for i in range(1,6)])
            ctx=SP.Context(FlowSession(d),scene=scene,first_scene=scene,tower=['b1','b2','b3','b4'])
            def plan(probe,to,**kwargs):
                if to=='table':
                    probe.block['to']={'table_m':[-.1,.2]}
                    return SP.Outcome('ok')
                return SP.Outcome('rejected')
            with patch.object(SP,'plan',side_effect=plan):
                candidates=S.blocks(ctx,5)
                for name in ['b4','b3']:
                    target=next(candidates);self.assertEqual(target['name'],name)
                    ctx.block=dict(target,_stack_buffer_complete=True);ctx.tower.pop()
                with self.assertRaises(S.StackBlocked):next(candidates)

    def test_buffer_has_its_own_count_and_reverses_a_prior_tower_completion(self):
        with tempfile.TemporaryDirectory() as d:
            events=[];ctx=SP.Context(FlowSession(d),block=dict(block('b1'),_stack_attempt='stack-001'),
                                     sink=lambda e,**f:events.append(dict(event=e,**f)))
            runner=O.Runner(ctx);runner.record('sorted')
            ctx.block['_stack_buffer']=[-.1,.2]
            runner.record('sorted')
            self.assertEqual((runner.counts['sorted'],runner.cleared),(0,1))
            self.assertEqual(events[-1]['event'],'pipeline_cleared')

    def test_tier_override_never_changes_global_profile(self):
        original=copy.deepcopy(C.G)
        world=Mock();world.tuning.search={'grasp_tiers':['full']}
        self.assertEqual(P.allowed_tiers(world),['full'])
        self.assertEqual(C.G,original)
        world.tuning.search={'grasp_tiers':['invented']}
        with self.assertRaises(ValueError):P.allowed_tiers(world)

    def test_known_tower_top_does_not_alias_its_support_at_the_same_xy(self):
        with tempfile.TemporaryDirectory() as d:
            lower,upper=block('b1'),dict(block('b2'),bottom_m=.03)
            scene=dict(objects=[lower,upper])
            current=dict(upper,_stack_attempt='stack-001',_stack_start=[90,105,5,5,92,30],
                         _stack_tuning={'search':{'grasp_tiers':['full']}})
            ctx=SP.Context(FlowSession(d),scene=scene,first_scene=scene,tower=['b1','b2'],block=current)
            with patch.object(SP.ST,'plan',return_value=dict(ok=False,reasons=['test refusal'])) as plan:
                SP.plan(ctx,to='table',table_m=[-.1,.2])
            self.assertEqual(plan.call_args.args[1]['pick'],'b2')

    def test_restored_two_layer_tower_is_not_dismantled_for_an_optional_third_layer(self):
        with tempfile.TemporaryDirectory() as d:
            scene=dict(objects=[block(f'b{i}',y=.20+i*.01) for i in range(1,5)])
            ctx=SP.Context(FlowSession(d),scene=scene,first_scene=scene,tower=['b1','b2'])
            def plan(probe,to,**kwargs):
                if to=='table':
                    probe.block['to']={'table_m':[-.1,.2]}
                    return SP.Outcome('ok')
                return SP.Outcome('ok' if len(probe.tower)==1 and probe.block['name']=='b3' else 'rejected')
            with patch.object(SP,'plan',side_effect=plan) as checked:
                candidates=S.blocks(ctx,4)
                clear=next(candidates);ctx.block=dict(clear,_stack_buffer_complete=True);ctx.tower.pop()
                place=next(candidates);self.assertEqual(place['name'],'b3')
                ctx.block=dict(place);ctx.tower.append('b3')
                with self.assertRaises(StopIteration):next(candidates)
                self.assertEqual(checked.call_count,4)


if __name__=='__main__':unittest.main()
