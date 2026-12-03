import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'sim'))
import bench


class Scene:
    def located(self,design,world):
        return dict(objects=[dict(kind='bin',name='bin2',design=design,**{'class':'kitchen'}),
                             dict(kind='bin',name='bin3',design=design,**{'class':'hazardous'})])


class BenchBinRoutingTest(unittest.TestCase):
    def test_auto_uses_shared_pair_policy_instead_of_truth_native_bin(self):
        for category, number in [('recyclable','bin2'),('other','bin3')]:
            result=bench.resolve_to({'bin':'auto'},Scene(),{},dict(category=category),{},'bins_acrylic_v2_pair')
            self.assertEqual(result['bin'],number)

    def test_missing_class_cannot_be_routed_from_a_truth_fallback(self):
        with self.assertRaises(RuntimeError):
            bench.resolve_to({'bin':'auto'},Scene(),{},dict(category=None),{},'bins_acrylic_v2_pair')


if __name__=='__main__':unittest.main()
