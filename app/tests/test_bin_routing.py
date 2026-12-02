import copy
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
sys.path.insert(0, str(ROOT/'src/pipeline'))
from pipeline.bins import BinSet
from pipeline.bin_routing import scene_bin
from flow import steps as SP
from flow.session import FlowSession


class BinRoutingTest(unittest.TestCase):
    def test_pair_routes_all_four_to_physical_bins(self):
        pair = BinSet('bins_acrylic_v2_pair')
        for category, number in [('recyclable',2),('kitchen',2),('hazardous',3),('other',3)]:
            self.assertEqual(pair.of_category(category).number, number)
        self.assertIsNone(pair.of_category('Blue'))
        self.assertIsNone(pair.of_category('unknown'))

    def test_top_level_pipeline_import_uses_same_routing(self):
        import bins
        self.assertEqual(bins.BinSet('bins_acrylic_v2_pair').of_category('other').number, 3)

    def test_four_bin_design_retains_native_routes_and_missing_bin_is_not_replaced(self):
        self.assertEqual(BinSet('bins_acrylic_v1').of_category('recyclable').number, 1)
        self.assertIsNone(BinSet('bins_acrylic_v2_pair', only=(3,)).of_category('recyclable'))

    def scene(self):
        return dict(objects=[dict(id=1,name='b1',kind='block',**{'class':'recyclable'},centre_m=[0,.24],size_m=[.03]*3),
             dict(id=2,name='bin2',kind='bin',design='bins_acrylic_v2_pair',**{'class':'kitchen'},
                  centre_m=[.095,.14],size_m=[.084,.084,.042],yaw_deg=0)])

    def test_flow_selects_same_physical_bin(self):
        sc=self.scene()
        self.assertEqual(scene_bin(sc['objects'],'recyclable')['name'],'bin2')
        self.assertIsNone(scene_bin(sc['objects'],'other'))

    def test_two_categories_share_capacity_in_flow_and_full_bin_never_plans(self):
        with tempfile.TemporaryDirectory() as d:
            sc=self.scene();ctx=SP.Context(FlowSession(d),scene=sc,first_scene=sc,block=copy.deepcopy(sc['objects'][0]))
            ctx.sorted=[dict(name=f'done{i}',centre_m=[-.05,.2],**{'class':c},to={'bin':'bin2'})
                        for i,c in enumerate(['kitchen','recyclable','kitchen','recyclable'])]
            with patch.object(SP.ST,'plan') as plan:
                out=SP.plan(ctx)
            self.assertEqual(out.result,'no_destination')
            self.assertIn('已满',out.summary)
            plan.assert_not_called()

    def test_seen_and_recorded_block_is_not_counted_twice(self):
        with tempfile.TemporaryDirectory() as d:
            sc=self.scene()
            for i in range(2,5):
                sc['objects'].append(dict(id=i+2,name=f'b{i}',kind='block',centre_m=[.095,.14],size_m=[.03]*3))
            ctx=SP.Context(FlowSession(d),scene=sc,first_scene=sc,block=copy.deepcopy(sc['objects'][0]))
            ctx.sorted=[dict(sc['objects'][-1],to={'bin':'bin2'})]
            with patch.object(SP.ST,'plan',return_value=dict(ok=False,reasons=['test refusal'])) as plan:
                out=SP.plan(ctx)
            self.assertEqual(out.result,'rejected')
            self.assertEqual(plan.call_args.args[1]['to']['bin'],'bin2')

    def test_rescan_renaming_cannot_reduce_a_full_bin_count(self):
        with tempfile.TemporaryDirectory() as d:
            initial=self.scene()
            initial['objects'].extend(dict(id=i,name=f'in{i}',kind='block',centre_m=[.095,.14],size_m=[.03]*3)
                                      for i in range(2))
            latest=self.scene()
            latest['objects'].extend(dict(id=i+10,name=f'b{i+2}',kind='block',centre_m=[.095,.14],size_m=[.03]*3)
                                     for i in range(3))  # one hidden; names overlap earlier source names
            ctx=SP.Context(FlowSession(d),scene=latest,first_scene=initial,block=copy.deepcopy(latest['objects'][0]))
            ctx.sorted=[dict(name=f'b{i+2}',centre_m=[-.05,.2],to={'bin':'bin2'}) for i in range(2)]
            with patch.object(SP.ST,'plan') as plan:
                out=SP.plan(ctx)
            self.assertEqual(out.result,'no_destination')
            plan.assert_not_called()


if __name__=='__main__':unittest.main()
