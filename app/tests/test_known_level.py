import copy
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from perception import stack as S
from test_stack_scan import make_views

POSES=[[89,105,35,-10],[89,125,15,-5]]
BASE=((.03,.185),0,0,'hazardous')
TOP=((.03,.185),1,0,'kitchen')


class KnownLevelTest(unittest.TestCase):
    def test_present_top_is_confirmed_without_multi_level_search(self):
        with patch.object(S.Solver,'hypotheses',side_effect=AssertionError('must not search levels')):
            result=S.verify_known_views(make_views([BASE,TOP],POSES),2,[3,18.5],'kitchen')
        self.assertEqual(result['result'],'confirmed')
        self.assertEqual(result['offset_mm'],0)
        self.assertFalse(result['scene_updated'])
        self.assertIsNone(result['yaw_error_deg'])

    def test_missing_top_and_same_category_support_are_not_confirmed(self):
        absent=S.verify_known_views(make_views([BASE],POSES),2,[3,18.5],'kitchen')
        self.assertEqual(absent['result'],'missing')
        same=S.verify_known_views(make_views([((.03,.185),0,0,'kitchen')],POSES),2,[3,18.5],'kitchen')
        self.assertNotEqual(same['result'],'confirmed')

    def test_offset_at_expected_height_is_measured(self):
        shifted=((.039,.185),1,0,'kitchen')
        result=S.verify_known_views(make_views([BASE,shifted],POSES),2,[3,18.5],'kitchen')
        self.assertEqual(result['result'],'offset')
        self.assertAlmostEqual(result['offset_mm'],9,delta=1.5)

    def test_duplicate_camera_and_cached_positive_frames_do_not_confirm(self):
        duplicate=S.verify_known_views(make_views([BASE,TOP],[POSES[0],POSES[0]]),2,[3,18.5],'kitchen')
        self.assertEqual(duplicate['result'],'uncertain')
        cached=make_views([BASE,TOP],POSES)
        for v in cached:v.meta['registration_only']=True
        current=make_views([BASE],POSES)
        for i,v in enumerate(current):v.index=i+len(cached)
        result=S.verify_known_views(cached+current,2,[3,18.5],'kitchen')
        self.assertEqual(result['result'],'missing')

    def test_cut_or_single_view_is_uncertain(self):
        views=make_views([BASE,TOP],POSES)
        for v in views:
            for b in v.boxes:b.cut=True
        self.assertEqual(S.verify_known_views(views,2,[3,18.5],'kitchen')['result'],'uncertain')
        self.assertEqual(S.verify_known_views(views[:1],2,[3,18.5],'kitchen')['result'],'uncertain')

    def test_invalid_layers_or_nonfinite_coordinates_are_rejected(self):
        for layers,xy in [(True,[3,18.5]),(0,[3,18.5]),(4,[3,18.5]),(2,[float('nan'),1]),(2,[True,1])]:
            with self.subTest(layers=layers,xy=xy),self.assertRaises(ValueError):
                S.verify_known_views([],layers,xy)


if __name__=='__main__':unittest.main()
