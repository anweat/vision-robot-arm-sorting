"""flow.stages.locate reuses the scene.json that the scan's refine just built.

2026-12-17 实机 round1：一次 10 视角扫描 90.7 s 里，refine 建场景 18.3 s、locate 又把同一份场景建了 18.3 s，
臂全程不动（`build_scene` 把 scene.json 写好了）。locate 现在在 scene.json 比 views.json 新时直接读它。
"""
import json
import os
import shutil
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import stages as ST  # noqa: E402
from flow.session import FlowSession  # noqa: E402

FIXTURE = Path(__file__).resolve().parent / "fixtures" / "locate_scene"


class LocateReuseTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sess = FlowSession(Path(self.tmp.name) / "s")
        scan = self.sess.path / "scan"
        scan.mkdir(parents=True)
        for name in ("scene.json", "views.json"):
            shutil.copy(FIXTURE / name, scan / name)
        written = time.time() - 60                # the scan's order; a git checkout writes them in any order
        os.utime(scan / "views.json", (written, written))
        os.utime(scan / "scene.json", (written + 5, written + 5))
        self.scan = scan
        self.scene = json.loads((FIXTURE / "scene.json").read_text(encoding="utf-8"))

    def tearDown(self):
        self.tmp.cleanup()

    def patch_build(self, calls):
        import run as R

        def build(run):
            calls.append(run)
            return self.scene

        old = R.build_scene
        R.build_scene = build
        self.addCleanup(setattr, R, "build_scene", old)

    def test_a_fresh_scene_is_read_not_rebuilt(self):
        calls = []
        self.patch_build(calls)
        out = ST.locate(self.sess)
        self.assertEqual(calls, [], "scene.json was newer than views.json: build_scene must not run")
        self.assertTrue(out["objects"])
        self.assertTrue(any(o["kind"] == "block" for o in out["objects"]))

    def test_a_stale_scene_is_rebuilt(self):
        (self.scan / "views.json").touch()
        future = time.time() + 5
        os.utime(self.scan / "views.json", (future, future))
        calls = []
        self.patch_build(calls)
        out = ST.locate(self.sess)
        self.assertEqual(len(calls), 1, "views.json is newer than scene.json: the scene must be rebuilt")
        self.assertTrue(out["objects"])

    def test_a_missing_scene_is_built(self):
        (self.scan / "scene.json").unlink()
        calls = []
        self.patch_build(calls)
        ST.locate(self.sess)
        self.assertEqual(len(calls), 1)


if __name__ == "__main__":
    unittest.main()
