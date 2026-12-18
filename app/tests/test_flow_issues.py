"""flow: the four known small problems of docs/current/55 流8, one regression test each.

1. `in_bin` used the bin's outer footprint, so a block resting against a bin was taken for sorted and left on
   the table without a word (the three blue-block positions of the 2026-12-10 sim record).
2. The phantom gate (`min_views` / `min_score`) ran on every scan, but the closing scan and the rescans inside a
   retry do not near-look, and there a real block is often seen from 1-2 views (that same record: b3, b4 dropped).
3. A jammed gripper skipped the block in `sort` but stopped `stack` / `carry`; all three stop now.
4. `--with` replaced the step's whole `with:` from the script instead of overriding the keys it names.
"""

import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import orchestrator as O            # noqa: E402
from flow import script as FS                 # noqa: E402
from flow import stages as ST                 # noqa: E402
from flow import steps as SP                  # noqa: E402
from flow.session import FlowSession          # noqa: E402

RECORD = ROOT.parent / "records" / "offline" / "2026-12-10-sort-sim-old-new.json"
DESIGN = "bins_acrylic_v2_pair"
BIN_SIZE_M = [0.084, 0.084, 0.042]      # config/bins_acrylic_v2_pair.json geometry_mm.outer / rim top


def record_scans() -> dict:
    return json.loads(RECORD.read_text(encoding="utf-8"))["same_pictures"]["new"]["scans"]


def scene_of(scan: dict) -> dict:
    """A located.json out of a recorded scan: sizes and the design are not in the record, so put them back."""
    objects = []
    for o in scan["objects"]:
        o = dict(o)
        if o["kind"] == "bin":
            o.update(size_m=list(BIN_SIZE_M), design=DESIGN)
        else:
            o.update(size_m=[0.03] * 3)
        objects.append(o)
    return dict(objects=objects)


class InBinTest(unittest.TestCase):
    def test_a_block_beside_a_bin_is_not_counted_as_sorted(self):
        """2026-12-10 三次整轮的第一次扫描：蓝块每次都紧挨 2 号桶（离桶心 3.9–4.3 cm），旧代码按外缘 4.2 cm 判，
        有一次把它当成已入桶，流程再也没碰它。"""
        scans = record_scans()
        for name, block_name in (("sort_new_01", "b2"), ("sort_old_01", "b2"), ("sortrun_01", "b1")):
            with self.subTest(scan=name):
                scene = scene_of(scans[name])
                block = next(o for o in scene["objects"] if o["name"] == block_name)
                bin2 = next(o for o in scene["objects"] if o["name"] == "bin2")
                d = max(abs(block["centre_m"][0] - bin2["centre_m"][0]),
                        abs(block["centre_m"][1] - bin2["centre_m"][1]))
                self.assertTrue(0.038 <= d <= 0.043, d)         # 紧挨桶：开口外、外缘附近
                self.assertIsNone(SP.in_bin(block, scene))
                self.assertIn(block_name, [b["name"] for b in SP.blocks(scene)])

    def test_a_block_inside_the_opening_is_still_sorted(self):
        scene = scene_of(record_scans()["sort_new_02"])         # b3 已经躺在 2 号桶里（离桶心 1.2 cm）
        block = next(o for o in scene["objects"] if o["name"] == "b3")
        self.assertEqual(SP.in_bin(block, scene), "bin2")
        self.assertNotIn("b3", [b["name"] for b in SP.blocks(scene)])

    def test_without_a_design_the_outer_size_is_all_there_is(self):
        scene = dict(objects=[dict(name="bin9", kind="bin", centre_m=[0.0, 0.0], yaw_deg=0.0,
                                   size_m=[0.084, 0.084, 0.042])])
        self.assertEqual(SP.in_bin(dict(centre_m=[0.030, 0.010]), scene), "bin9")


class NoiseGateTest(unittest.TestCase):
    def scene(self):
        return dict(objects=[dict(name="b1", kind="block", centre_m=[0.0, 0.20], size_m=[0.03] * 3,
                                  views=1, score=0.2)])

    def test_a_later_scan_keeps_low_view_blocks(self):
        with tempfile.TemporaryDirectory() as d:
            ctx = SP.Context(FlowSession(Path(d) / "s"))
            sub = FlowSession(Path(d) / "s" / "scan_02")
            sub.save("located.json", self.scene())
            ctx.scans = 2
            self.assertEqual(SP._noise_gate(ctx, sub, sub.load("located.json"), 3, 0.3), [])
            self.assertFalse(sub.load("located.json")["objects"][0].get("noise", False))
            self.assertTrue(any(r["event"] == "noise_gate_skipped"
                                for r in [json.loads(l) for l in (sub.path / "flow.jsonl").read_text().splitlines()]))

    def test_the_first_scan_still_drops_phantoms(self):
        with tempfile.TemporaryDirectory() as d:
            ctx = SP.Context(FlowSession(Path(d) / "s"))
            sub = FlowSession(Path(d) / "s" / "scan_01")
            sub.save("located.json", self.scene())
            ctx.scans = 1
            self.assertEqual(SP._noise_gate(ctx, sub, sub.load("located.json"), 3, 0.3), ["b1"])
            self.assertTrue(sub.load("located.json")["objects"][0]["noise"])


class JammedTest(unittest.TestCase):
    def checks(self, actions):
        """Every `step: check` in a script, wherever it sits (on_result, do, retry, repeat)."""
        for a in actions or []:
            if not isinstance(a, dict):
                continue
            if a.get("step") == "check":
                yield a
            for sub in (a.get("on_result") or {}).values():
                yield from self.checks(sub)
            if isinstance(a.get("do"), list):
                yield from self.checks(a["do"])
            if isinstance(a.get("retry"), dict):
                yield from self.checks(a["retry"].get("do") or [])
                yield from self.checks(a["retry"].get("else") or [])
            if isinstance(a.get("repeat"), dict):
                yield from self.checks(a["repeat"].get("do") or [])

    def test_every_script_stops_the_round_on_a_jammed_gripper(self):
        for name in ("sort", "retry", "stack", "carry"):
            script = O.load_script(ROOT / "config" / "flows" / f"{name}.yaml")
            found = list(self.checks(script["steps"]))
            self.assertTrue(found, name)
            for step in found:
                branch = (step.get("on_result") or {}).get("jammed")
                self.assertIsNotNone(branch, f"{name}: check 没有 jammed 分支")
                alarm = branch[-1]
                self.assertEqual(alarm.get("alarm"), "jammed", f"{name}: {branch}")
                self.assertEqual(alarm.get("then"), "stop", f"{name}: {branch}")
                FS.validate(script)


class WithTest(unittest.TestCase):
    def test_with_only_overrides_the_keys_it_names(self):
        with tempfile.TemporaryDirectory() as d:
            sess = FlowSession(Path(d) / "s")
            sess.save("located.json", dict(objects=[dict(name="b1", kind="block", centre_m=[0.0, 0.20],
                                                         size_m=[0.03] * 3)]))
            ST.build_map(sess)
            captured = {}

            def fake_plan(ctx, **kw):
                captured.update(kw)
                return SP.Outcome("ok", "test")

            with patch.dict(O.STEPS, plan=fake_plan):
                rc = O.main(["--step", "plan", "--session", str(sess.path), "--with", '{"levels": 2}'])
            self.assertEqual(rc, 0)
            # sort.yaml 里 plan 的 with 是 {to: by_class}：--with 只加了 levels，没有把 to 丢掉
            self.assertEqual(captured, {"to": "by_class", "levels": 2})


if __name__ == "__main__":
    unittest.main()
