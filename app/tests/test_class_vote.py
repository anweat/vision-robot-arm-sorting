"""类别判定：按视角投票 + 置信度门槛（2026-12-04）。

真实数据背景：一轮扫描里蓝色块的检测器给 kitchen 0.222（颜色没读出来、无贴纸），旧逻辑直接按
kitchen 进了厨余桶。新逻辑要求“领先类占 ≥60% 视角、至少 2 个视角、置信度和 ≥0.35”，达不到就判
uncertain，由流程跳过而不是硬分桶。
"""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "tools"))
sys.path.insert(0, str(ROOT / "src"))

from perception import blocks as R  # noqa: E402


def cube(boxes, colour=None, sticker=None):
    """A scene cube with per-view detector boxes [(view, category, conf), …]."""
    votes = {}
    for _, cat, conf in boxes:
        votes[cat] = round(votes.get(cat, 0.0) + conf, 2)
    return dict(colour=colour, sticker=sticker,
                detector=dict(votes=votes, views=len({v for v, _, _ in boxes}),
                              boxes=[dict(view=v, bbox=[0, 0, 10, 10], category=c, conf=f) for v, c, f in boxes]))


class CategorizeTest(unittest.TestCase):
    def test_a_coloured_top_decides(self):
        c = cube([(1, "kitchen", 0.9), (2, "kitchen", 0.8)], colour="blue")
        self.assertEqual(R.categorize(c)[0], "recyclable")      # 蓝色 → 可回收，覆盖检测器
        self.assertFalse(c.get("class_uncertain"))

    def test_four_agreeing_views_decide(self):
        c = cube([(i, "hazardous", 0.6) for i in range(1, 5)])
        cls, why = R.categorize(c)
        self.assertEqual(cls, "hazardous")
        self.assertIn("vote", why)
        self.assertAlmostEqual(c["class_conf"], 1.0)

    def test_a_narrow_majority_still_counts(self):
        c = cube([(1, "kitchen", 0.5), (2, "kitchen", 0.5), (3, "kitchen", 0.5), (4, "other", 0.5), (5, "other", 0.5)])
        cls, _ = R.categorize(c)                                # 3/5 = 0.6，刚好达标
        self.assertEqual(cls, "kitchen")

    def test_a_single_weak_view_is_uncertain_not_a_guess(self):
        """2026-12-04 的蓝色块：kitchen 0.222、颜色缺失、无贴纸 → 以前直接进厨余桶。"""
        c = cube([(1, "kitchen", 0.222)])
        cls, why = R.categorize(c)
        self.assertIsNone(cls)
        self.assertTrue(c["class_uncertain"])
        self.assertIn("uncertain", why)

    def test_a_weak_vote_with_a_sticker_falls_back_to_the_sticker(self):
        c = cube([(1, "kitchen", 0.2)], sticker=dict(label="Syringe", category="hazardous", conf=0.93))
        cls, _ = R.categorize(c)
        self.assertEqual(cls, "hazardous")
        self.assertFalse(c.get("class_uncertain"))

    def test_one_view_disagreeing_does_not_win_by_confidence(self):
        """按视角投票：一个 0.95 的高分视角不能压过 3 个 0.5 的视角。"""
        c = cube([(1, "other", 0.95), (2, "kitchen", 0.5), (3, "kitchen", 0.5), (4, "kitchen", 0.5)])
        self.assertEqual(R.categorize(c)[0], "kitchen")

    def test_no_detector_votes_at_all_is_uncertain(self):
        c = dict(colour=None, sticker=None, detector=dict(votes={}, views=0, boxes=[]))
        self.assertIsNone(R.categorize(c)[0])
        self.assertTrue(c["class_uncertain"])


if __name__ == "__main__":
    unittest.main()
