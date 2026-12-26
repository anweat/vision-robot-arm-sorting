"""order: stack_auto (src/flow/stack_auto.py): the choice, and when it may scan again."""
import sys
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from flow import orchestrator as O, script as F, stack_auto as A, stages as ST, steps as SP
from flow.session import FlowSession

STACK3 = Path(__file__).resolve().parents[1] / "config/flows/stack3.yaml"


def block(name, x, y=.24):
    return dict(id=int(name[1:]), name=name, kind="block", centre_m=[x, y], size_m=[.03] * 3, yaw_deg=0.)


def summary(j5, off=0., tier="full"):
    return dict(j5=j5, grasp=dict(residual_deg=off), grasp_tier=tier)


class ChanceTest(unittest.TestCase):
    def test_order_of_the_measured_cases(self):
        aligned, twisted, far = A.chance(summary(93)), A.chance(summary(92, 25)), A.chance(summary(126))
        self.assertTrue(aligned > twisted > far)
        self.assertEqual(far, A.chance(summary(62)))
        self.assertEqual(A.chance(summary(93, tier="pipeline")), 0)   # ignores the neighbours: never worth it


class LoopTest(unittest.TestCase):
    """The generator with the planning replaced; `drive` plays the script body."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        scene = dict(objects=[block("b1", 0., .20), block("b2", -.06), block("b3", .06)])
        self.ctx = SP.Context(FlowSession(self.dir.name), scene=scene, first_scene=scene)
        self.scans = 0

    def rescan(self):
        self.assertEqual(self.ctx.tower, [])
        self.scans += 1
        return "done"

    def drive(self, holds):
        """holds: result of each grasp in turn. Returns the names yielded."""
        order, holds, b = [], list(holds), {o["name"]: o for o in self.ctx.scene["objects"]}
        with patch.object(A.Chooser, "start", lambda c: (b["b1"], b["b2"])), \
                patch.object(A.Chooser, "next_on_tower", lambda c, ctx=None: (.9, b["b3"], None)):
            for chosen in A.blocks(self.ctx, 3, self.rescan):
                self.ctx.block = dict(chosen)
                order.append(chosen["name"])
                if not self.ctx.tower or holds.pop(0):
                    self.ctx.tower.append(chosen["name"])
        return order

    def test_three_levels(self):
        self.assertEqual(self.drive([True, True]), ["b1", "b2", "b3"])
        self.assertEqual((self.ctx.tower, self.scans), (["b1", "b2", "b3"], 0))

    def test_a_miss_before_anything_is_stacked_scans_and_chooses_again(self):
        self.assertEqual(self.drive([False, True, True]), ["b1", "b2", "b1", "b2", "b3"])
        self.assertEqual((len(self.ctx.tower), self.scans), (3, 1))

    def test_a_miss_beside_a_tower_ends_the_run_without_a_scan(self):
        self.assertEqual(self.drive([True, False]), ["b1", "b2", "b3"])
        self.assertEqual((self.ctx.tower, self.scans), (["b1", "b2"], 0))

    def test_retries_are_bounded(self):
        self.drive([False] * 9)
        self.assertEqual(self.scans, A.MAX_RETRIES)

    def test_a_failed_rescan_ends_the_run(self):
        self.rescan = lambda: "failed"
        self.assertEqual(self.drive([False, True]), ["b1", "b2"])

    def test_no_feasible_pair_yields_nothing(self):
        with patch.object(SP, "plan", return_value=SP.Outcome("rejected")):
            self.assertEqual(list(A.blocks(self.ctx, 3, self.rescan)), [])
        self.assertEqual((self.ctx.tower, self.ctx.block, self.scans), ([], None, 0))

    def test_nothing_moves_when_only_two_levels_plan(self):
        found = (.9, A.prepared(block("b2", 0.)), replace(self.ctx, tower=["b1", "b2"]))
        with patch.object(A.Chooser, "grasp", lambda c, ctx, name: found), patch.object(SP, "_scene_after_place"), \
                patch.object(A.Chooser, "next_on_tower", lambda c, ctx=None: None):
            with self.assertRaisesRegex(A.NoTower, "叠不到 3 层"):
                next(A.blocks(self.ctx, 3, self.rescan))
            self.assertIsNotNone(A.Chooser(self.ctx, 2).start())        # two were asked: two will do

    def test_the_wider_lean_is_only_there_while_this_order_runs(self):
        limits = A.RL.C.R["max_block_tilt_deg"]
        before = dict(limits)
        run = A.blocks(self.ctx, 3, self.rescan)
        with patch.object(A, "_blocks", lambda *a: iter([1, 2])):
            next(run)
            self.assertEqual(limits["stack"], A.STACK_TILT_DEG)
            run.close()                                                 # a stop or an alarm ends it halfway
        self.assertEqual(limits, before)

    def test_phantoms_of_the_rescan_are_not_chosen(self):
        def rescan():
            ghost = dict(block("b9", .061, .152), score=.086, views=1)
            self.ctx.scene = dict(objects=[block("b1", 0., .2), block("b2", -.06), block("b3", .06), ghost])
            return "done"
        self.rescan, seen = rescan, []
        start = lambda c: seen.append([o["name"] for o in SP.blocks(c.ctx.scene)]) or None
        b = {o["name"]: o for o in self.ctx.scene["objects"]}
        with patch.object(A.Chooser, "start", lambda c: start(c) or ((b["b1"], b["b2"]) if len(seen) == 1 else None)):
            for chosen in A.blocks(self.ctx, 3, self.rescan):
                self.ctx.block = dict(chosen)
                if not self.ctx.tower:
                    self.ctx.tower.append(chosen["name"])
        self.assertEqual(seen, [["b1", "b2", "b3"]] * 2)

    def test_the_tower_is_kept_when_no_clear_grasp_is_left(self):
        order, scene = [], {o["name"]: o for o in self.ctx.scene["objects"]}
        with patch.object(A.Chooser, "start", lambda c: (scene["b1"], scene["b2"])), \
                patch.object(A.Chooser, "next_on_tower", lambda c, ctx=None: None):
            for chosen in A.blocks(self.ctx, 3, self.rescan):
                order.append(chosen["name"])
                self.ctx.tower.append(chosen["name"])
        self.assertEqual((order, self.scans), (["b1", "b2"], 0))

    def test_every_block_put_on_the_tower_carries_the_clear_tiers_into_the_plan(self):
        seen = []
        with patch.object(SP, "plan", side_effect=lambda c, **k: seen.append(c.block) or SP.Outcome("rejected")):
            A.Chooser(self.ctx, 3).start()
        self.assertEqual(len(seen), 6)
        for b in seen + [A.prepared(block("b1", 0.))]:
            self.assertEqual(b["_stack_tuning"]["search"]["grasp_tiers"], ["full", "touching"])

    def test_the_j5_that_missed_is_avoided_only_where_it_missed(self):
        c = A.Chooser(self.ctx, 3)
        c.missed = dict(block("b2", -.06), failed_j5=[68.])
        self.assertEqual(c._avoid(block("b1", -.05)), [68.])
        self.assertEqual(c._avoid(block("b1", .06)), [])


class TowerInTheWayTest(unittest.TestCase):
    """2026-12-23, real scan: red 20 cm out, blue put on it, green behind. The gripper's servo came down on blue."""

    def test_the_grasp_that_hit_the_tower_is_refused(self):
        found = dict(b1=(-.003, .1971, 23.5), b2=(-.05, .264, -19.7), b3=(.032, .266, 9.))
        with tempfile.TemporaryDirectory() as d:
            scan = FlowSession(Path(d) / "scan_01")
            scan.save("located.json", dict(table_z_m=-.0087, objects=[
                dict(block(n, x, y), yaw_deg=yaw, score=.7, source="test") for n, (x, y, yaw) in found.items()]))
            ST.build_map(scan)
            scene = scan.load("located.json")
            ctx = SP.Context(FlowSession(d), scene=scene, first_scene=scene, map_path=scan.file("collision_map.json"))
            chooser = A.Chooser(ctx, 3)
            second = chooser.grasp(replace(ctx, tower=["b1"]), "b3")
            self.assertIsNotNone(second)
            SP._scene_after_place(second[2])
            self.assertEqual(second[2].tower, ["b1", "b3"])
            old = replace(second[2], sess=FlowSession(Path(d) / "old"), block=dict(second[2].scene["objects"][1]))
            self.assertEqual(old.block["name"], "b2")
            self.assertEqual(SP.plan(old, to="stack", on="top", levels=3).result, "rejected")   # nor by default tiers
            self.assertIsNone(chooser.next_on_tower(second[2]))


class ScriptTest(unittest.TestCase):
    def test_stack3_checks_and_makes_no_sound(self):
        script = O.load_script(STACK3)
        checked = F.check(script)
        self.assertTrue(checked["ok"], checked["errors"])
        self.assertNotIn("buzzer", checked["uses"])

    def test_the_other_orders_never_reach_this_module(self):
        for order in (None, "reach", "scene"):
            with tempfile.TemporaryDirectory() as d, patch.object(A, "blocks") as auto:
                scene = dict(objects=[block("b1", .05), block("b2", 0., .2)])
                ctx = SP.Context(FlowSession(d), scene=scene, first_scene=scene)
                loop = dict(for_each="blocks", do=[dict(record="skipped")], **(dict(order=order) if order else {}))
                O.Runner(ctx, dict(steps=[loop])).for_each(loop, "steps[0]")
                auto.assert_not_called()


if __name__ == "__main__":
    unittest.main()
