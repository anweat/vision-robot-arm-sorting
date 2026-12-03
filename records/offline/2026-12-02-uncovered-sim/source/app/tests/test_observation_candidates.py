"""Safety gates, bounded observations and execution-model retention."""
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'app/src'))
from flow import steps as SP, stages as ST, script as FS, orchestrator as O
from flow.refine_options import validate
from flow.session import FlowSession
from pipeline import observation as B


class CandidateTest(unittest.TestCase):
    def test_refine_options_accept_old_modes_and_bounded_object(self):
        for value in (False,True,'block',dict(mode='weak',rounds=2,max_views=8)):
            r=FS.check(dict(name='probe',steps=[dict(step='scan',**{'with':dict(refine=value)})]))
            self.assertTrue(r['ok'],r)

    def test_limits_and_unknown_keys_are_rejected_before_run(self):
        for value in (dict(rounds=3),dict(max_views=9),dict(rounds=True),dict(mode='turn'),dict(typo=1),dict(max_views=0)):
            with self.assertRaises(ValueError):validate(value)
            self.assertFalse(FS.check(dict(name='probe',steps=[dict(step='scan',**{'with':dict(refine=value)})]))['ok'])

    def test_real_script_is_refused_before_earlier_home(self):
        for a in (dict(step='look'),dict(step='scan',**{'with':dict(refine=dict(mode='weak'))})):
            with tempfile.TemporaryDirectory() as td,patch.object(ST,'_is_sim',return_value=False),patch.dict(O.STEPS,home=unittest.mock.Mock()) as _:
                home=O.STEPS['home'];ctx=SP.Context(FlowSession(td),console='http://127.0.0.1:9999',really=True)
                r=O.Runner(ctx,dict(name='probe',steps=[dict(step='home'),a])).run()
                self.assertEqual(r['state'],'stopped');home.assert_not_called()

    def test_direct_look_refuses_hardware_and_dry_run(self):
        from flow.inspection import inspect_tower
        with tempfile.TemporaryDirectory() as td,patch.object(ST,'_is_sim',return_value=False):
            ctx=SP.Context(FlowSession(td),really=True,console='http://127.0.0.1:9999')
            with self.assertRaises(RuntimeError):inspect_tower(ctx)
            ctx.really=False
            with self.assertRaises(RuntimeError):inspect_tower(ctx)

    def test_missing_look_stops_loop_and_does_not_record_sorted(self):
        with tempfile.TemporaryDirectory() as td,patch.object(ST,'_is_sim',return_value=True):
            scene=dict(objects=[dict(name='b',kind='block',centre_m=[0,.2],size_m=[.03]*3)])
            ctx=SP.Context(FlowSession(td),scene=scene,first_scene=scene,really=True,console='http://127.0.0.1:9999')
            with patch.dict(O.STEPS,look=lambda c,**k:SP.Outcome('missing','removed')):
                r=O.Runner(ctx,dict(name='probe',steps=[dict(for_each='blocks',do=[dict(step='look'),dict(record='sorted')])])).run()
            self.assertEqual(r['state'],'stopped');self.assertEqual(r['sorted'],0)

    def test_single_view_is_weak_even_with_good_coverage(self):
        self.assertTrue(B.weak(dict(coverage=1,score=1,checks=dict(result='roi agrees'),detector=dict(views=1))))

    def test_tower_observation_does_not_overwrite_execution_geometry(self):
        previous=dict(objects=[dict(name='base',kind='block',centre_m=[.03,.25],bottom_m=0),
                               dict(name='top',kind='block',centre_m=[.03,.25],bottom_m=.03)])
        observed=dict(objects=[dict(name='phantom',kind='block',centre_m=[.031,.25],bottom_m=0),
                               dict(name='other',kind='block',centre_m=[-.09,.25],bottom_m=0)])
        original=copy.deepcopy(previous)
        merged=B.reconcile_towers(observed,previous,['base','top'])
        self.assertEqual({o['name'] for o in merged['objects']},{'base','top','other'})
        self.assertEqual(next(o for o in merged['objects'] if o['name']=='top')['bottom_m'],.03)
        self.assertEqual(previous,original)
        self.assertTrue(all(o.get('confirmation')=='uncertain' for o in merged['objects'] if o['name']!='other'))

    def test_repeated_pose_never_consumes_another_image(self):
        import run as R
        import console_grasp as G
        with tempfile.TemporaryDirectory() as td:
            folder=Path(td);(folder/'views.json').write_text('[]')
            cube=dict(map_cm=[-9,18.5],coverage=.5,score=.2,detector=dict(views=1))
            scene=dict(cubes=[cube],registration={})
            def refine(folder,scene,session):
                try:G.look_pose(0,.2,[90]*6)
                except G.ConsoleError:return scene
                rows=json.loads((folder/'views.json').read_text());rows.append(dict(image='unit-fixture'))
                (folder/'views.json').write_text(json.dumps(rows));return scene
            with patch.object(R,'refine',side_effect=refine),patch.object(R,'use_registration'),patch.object(G,'look_pose',return_value=[90,100,10,5]),patch.object(G,'map_to_base',return_value=(0,.25)),patch.object(G,'log'):
                B.refine_bounded(folder,scene,None,dict(rounds=2,max_views=8))
            r=json.loads((folder/'bounded_observation.json').read_text())
            self.assertEqual(r['added_views'],1);self.assertLessEqual(len(r['rounds']),2)
            self.assertEqual(r['scene']['cubes'][0]['confirmation'],'uncertain')

    def test_uncertain_candidate_never_reaches_motion_planner(self):
        with tempfile.TemporaryDirectory() as td:
            obj=dict(name='b',kind='block',centre_m=[0,.2],size_m=[.03]*3,confirmation='uncertain')
            scene=dict(objects=[obj])
            ctx=SP.Context(FlowSession(td),scene=scene,first_scene=scene,block=obj)
            with patch.object(ST,'plan') as planner:
                r=SP.plan(ctx,to='table',table_m=[-.08,.22])
            self.assertEqual(r.result,'rejected');planner.assert_not_called()

    def test_rescan_renaming_cannot_duplicate_tower_names_or_map_ids(self):
        previous=dict(objects=[dict(id=1,name='b1',kind='block',centre_m=[.03,.25],bottom_m=0),
                               dict(id=2,name='b2',kind='block',centre_m=[.03,.25],bottom_m=.03)])
        observed=dict(objects=[dict(id=1,name='b1',kind='block',centre_m=[-.09,.25],bottom_m=0)])
        r=B.reconcile_towers(observed,previous,['b1','b2'])
        self.assertEqual(len(r['objects']),3)
        self.assertEqual(len({o['name'] for o in r['objects']}),3)
        self.assertEqual(len({o['id'] for o in r['objects']}),3)
        self.assertEqual(next(o for o in r['objects'] if o['name']=='b1')['centre_m'],[.03,.25])

    def test_outside_image_coverage_is_zero_not_nan(self):
        import numpy as np
        import run as R
        weight=np.ones((10,10))
        self.assertEqual(R._coverage(weight,20,30,20,30),0)
        self.assertEqual(R._coverage(weight,-30,-20,-30,-20),0)

    def test_partial_coverage_uses_only_observed_image_region(self):
        import numpy as np
        import run as R
        weight=np.zeros((10,10));weight[:,5:]=1
        self.assertEqual(R._coverage(weight,0,10,0,10),.5)
        self.assertEqual(R._coverage(weight,-5,5,5,15),1)
