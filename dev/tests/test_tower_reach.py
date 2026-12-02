"""ST2 cross-check: the coarse grid uses forward kinematics and checks full meshes."""
import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import tower_reach as R


class ReachTest(unittest.TestCase):
    def test_forward_grid_uses_the_held_model_and_respects_sampled_joint_limits(self):
        held = R.GR.held_default()
        qs, pts = R.fk_grid(held, step=30)
        self.assertGreater(len(qs), 100)
        for i in (0, len(qs)//2, len(qs)-1):
            expected, _ = R.GR.held_base(qs[i].tolist(), held)
            np.testing.assert_allclose(pts[i], expected)
        for j in (2,3,4):
            self.assertGreaterEqual(qs[:,j-1].min(), R.C.LIMITS[j][0])
            self.assertLessEqual(qs[:,j-1].max(), R.C.LIMITS[j][1])

    def test_infinite_no_obstacle_margins_are_null_in_strict_json(self):
        self.assertEqual(R.clean(dict(clearance=float('inf'), q=[1., float('nan')])), dict(clearance=None,q=[1.,None]))

    def test_lower_and_open_finger_retreat_are_checked_as_well_as_the_final_pose(self):
        from unittest.mock import patch
        from planning.motion import Check
        from types import SimpleNamespace
        rel = SimpleNamespace(placed=None, above=[0]*5, pose=[0]*5, opening=SimpleNamespace(delta=0), checks={}, pitch=140, j5=92)
        world = SimpleNamespace(with_extra=lambda *a: world, tuning=SimpleNamespace(target_touch=lambda: 0))
        held = SimpleNamespace(side=.03)
        with patch.object(R.RL, 'candidates', return_value=[rel]), patch.object(R.RL, 'world_for', return_value=world), \
             patch.object(R.RT, 'table_allowance', return_value=0), \
             patch.object(R.K, 'move_check', side_effect=[Check(), Check(obstacles=-.001)]):
            why=[]
            self.assertEqual(R.checked_releases(world, [0]*5, held, None, why), [])
            self.assertIn('back-off refused', why[-1])


if __name__ == '__main__':
    unittest.main()
