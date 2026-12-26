"""Finding a known block again after a rescan (flow.steps relocate / verify): numbers from the real rescans of
2026-12-23, where the printed page gave 1-6 false blocks each time."""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from flow import steps as SP
from flow.session import FlowSession
from planning import planner as P
from planning import checks as K
import planning
import solve


def seen(name, x, y, cls=None, sticker=None, score=.6, views=4, **more):
    return dict(id=int(name[1:]), name=name, kind="block", centre_m=[x, y], size_m=[.03] * 3, yaw_deg=0., score=score,
                views=views, sticker=sticker and dict(label=sticker), **{"class": cls}, **more)


class RescanTest(unittest.TestCase):
    def ctx(self, first, now, block=None, placed=()):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return SP.Context(FlowSession(d.name), scene=dict(objects=now), first_scene=dict(objects=first), block=block,
                          sorted=[dict(b, to=dict(bin="bin2")) for b in first if b["name"] in placed])

    def test_run_172627_the_pushed_green_block_not_the_print_beside_its_old_place(self):
        green = seen("b1", .052, .188, "kitchen", "Fish_bone", failed_j5=[72.])
        red = seen("b2", -.058, .257, "hazardous", "Syringe")
        now = [seen("b1", -.058, .257, "hazardous", "Syringe"), seen("b2", .028, .289, "kitchen", "Fish_bone", .251),
               seen("b3", .050, .205, None, None, .179, 2, class_uncertain=True)]
        ctx = self.ctx([green, red], now, dict(green))
        self.assertEqual(SP.relocate(ctx).result, "found")
        self.assertEqual((ctx.block["name"], ctx.block["centre_m"], ctx.block["failed_j5"]), ("b1", [.028, .289], [72.]))

    def test_only_print_left_means_gone(self):
        a = seen("b1", .05, .19, "kitchen", "Fish_bone")
        self.assertEqual(SP.relocate(self.ctx([a], [seen("b4", .05, .2, None, None, .18, 2)], dict(a))).result, "gone")

    def test_another_known_block_of_the_class_is_not_taken_for_it(self):
        a, b = seen("b1", .05, .19, "kitchen", "Fish_bone"), seen("b2", -.06, .25, "kitchen", "Bone")
        self.assertEqual(SP.relocate(self.ctx([a, b], [seen("b1", -.06, .25, "kitchen", "Bone")], dict(a))).result, "gone")

    def test_a_weak_reading_with_its_sticker_or_many_views_is_a_block(self):
        self.assertFalse(SP._weak(seen("b1", 0, .2, sticker="Fish_bone", score=.25)))
        self.assertFalse(SP._weak(seen("b1", 0, .2, score=.225, views=7)))
        self.assertFalse(SP._weak({k: v for k, v in seen("b1", 0, .2).items() if k != "score"}))
        self.assertTrue(SP._weak(seen("b1", 0, .2, score=.23, views=None)))

    def test_verify_does_not_count_print_as_a_block_left_behind(self):
        a, b = seen("b1", .004, .263, "kitchen", "Fish_bone"), seen("b2", -.06, .25, "hazardous", "Syringe")
        ghosts = [seen("b1", .004, .263, "other", None, .228, None), seen("b2", .036, .275, None, None, .23, None)]
        out = SP.verify(self.ctx([a, b], ghosts, placed=("b1", "b2")))
        self.assertEqual((out.result, out.data["after"]), ("ok", 0), out.summary)
        out = SP.verify(self.ctx([a, b], [a] + ghosts[1:], placed=("b1", "b2")))
        self.assertEqual((out.result, out.data["left"]), ("mismatch", ["b1"]))

    def test_verify_says_so_when_nothing_was_put_away(self):
        a = seen("b1", .05, .19, "kitchen", "Fish_bone")
        self.assertIn("一块都没有放走", SP.verify(self.ctx([a], [a])).summary)


class TowerClearanceTest(unittest.TestCase):
    """Relaxed solving tiers may come near a block on the table, never near a tower."""

    def world(self, bottom):
        objects = [dict(seen("b1", 0., .2), source="t"), dict(seen("b2", 0. if bottom else -.06, .2), bottom_m=bottom, source="t"),
                   dict(seen("b3", .06, .25), source="t")]
        return planning.world(solve.collision_map(dict(table_z_m=-.0087, objects=objects), (), None, None))

    def test_a_tower_keeps_every_clearance_in_every_tier(self):
        w = self.world(.03)
        self.assertEqual(P.tower_labels(w), {1, 2})
        near = P.touching(w, skip=(3,))
        self.assertEqual((near.block_labels(), list(near.exclude), near.extra), (w.block_labels(), [], []))
        self.assertEqual(near.tuning.neighbour(), w.tuning.neighbour())

    def test_without_a_tower_the_tiers_are_as_before(self):
        w = self.world(0.)
        self.assertEqual(P.tower_labels(w), set())
        near = P.touching(w, skip=(3,))
        self.assertEqual((sorted(near.exclude), len(near.extra)), ([1, 2], 2))
        self.assertLess(near.tuning.neighbour(), w.tuning.neighbour())


if __name__ == "__main__":
    unittest.main()
