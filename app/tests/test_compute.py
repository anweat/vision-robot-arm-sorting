"""compute: the host service's plan/map, the board's routing and its local fallback (docs/current/53)."""
import json
import shutil
import sys
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "tools"))
SCAN_FIXTURE = Path(__file__).resolve().parent / "fixtures" / "locate_scene"

import compute  # noqa: E402
from planning import scene as S  # noqa: E402
from planning.collision_map import CollisionMap  # noqa: E402
from planning.tuning import default as tuning_default  # noqa: E402

TZ = tuning_default().table_z


def map_and_task():
    m = CollisionMap.from_boxes([S.block(0.0, 0.20, 0.0, "a")], TZ)
    m.add_object(S.bin_boxes((0.095, 0.14), 0.0, "bin2"),
                 dict(name="bin2", kind="bin", centre_m=[0.095, 0.14], size_m=[0.084, 0.084, 0.042]))
    return m, {"pick": "a", "to": {"bin": "bin2", "mode": "set"}}


def serve():
    """The host service in a thread on a free port."""
    import compute_server
    srv = ThreadingHTTPServer(("127.0.0.1", 0), compute_server.Handler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


class ComputeTest(unittest.TestCase):
    def setUp(self):
        self.old = compute.settings
        self.addCleanup(setattr, compute, "settings", self.old)

    def route(self, cfg):
        compute.settings = lambda: cfg

    def test_local_when_not_configured(self):
        self.route(None)
        m, task = map_and_task()
        out, info = compute.plan(m, task)
        self.assertTrue(out["ok"], out["reasons"])
        self.assertEqual(info["route"], "local")

    def test_the_host_computes_the_same_plan(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        self.route(dict(url=url, timeout_s=10))
        m, task = map_and_task()
        local, _ = compute.plan(m, task)                      # not configured yet -> local
        self.route(dict(url=url, timeout_s=10))
        remote, info = compute.plan(m, task)
        self.assertEqual(info["route"], "remote", info)
        self.assertTrue(remote["ok"], remote["reasons"])
        self.assertEqual([s["name"] for s in remote["steps"]], [s["name"] for s in local["steps"]])
        self.assertEqual([s["command"] for s in remote["steps"]], [s["command"] for s in local["steps"]])

    def test_the_host_builds_the_same_map(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        located = {"table_z_m": TZ, "objects": [
            dict(id=1, name="a", kind="block", centre_m=[0.0, 0.20], yaw_deg=0.0, size_m=[0.03, 0.03, 0.03])]}
        local, _ = compute.build_map(located)
        self.route(dict(url=url, timeout_s=10))
        remote, info = compute.build_map(located)
        self.assertEqual(info["route"], "remote", info)
        self.assertTrue(np.array_equal(remote.height, local.height))
        self.assertTrue(np.array_equal(remote.labels, local.labels))

    def test_a_dead_host_falls_back_to_local(self):
        self.route(dict(url="http://127.0.0.1:9", timeout_s=1))
        m, task = map_and_task()
        out, info = compute.plan(m, task)
        self.assertEqual(info["route"], "local")
        self.assertIn("reason", info)
        self.assertTrue(out["ok"], out["reasons"])

    def test_the_map_request_carries_the_given_tuning(self):
        """2026-12-17 (anweat): build_map sent the config file's tuning even when a Tuning was passed in."""
        from planning import tuning as TU

        located = {"table_z_m": TZ, "objects": [
            dict(id=1, name="a", kind="block", centre_m=[0.0, 0.20], yaw_deg=0.0, size_m=[0.03, 0.03, 0.03])]}
        t = TU.load(overrides={"trims": {"j5_trim_deg": -2}})
        local = compute._map_local(located, (), None, t).to_dict()
        captured = {}

        def fake(kind, payload, timeout):
            captured.update(kind=kind, payload=payload)
            return dict(ok=True, result=local, server=compute._client_identity())

        old, compute._post = compute._post, fake
        try:
            self.route(dict(url="http://host", timeout_s=10, tasks=["map"]))
            m, info = compute.build_map(located, (), None, t)
        finally:
            compute._post = old
        self.assertEqual(info["route"], "remote", info)
        self.assertEqual(captured["kind"], "map")
        self.assertEqual(captured["payload"]["tuning"]["trims"]["j5_trim_deg"], -2)

    def test_a_mismatched_host_is_refused_and_the_reason_kept(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        self.route(dict(url=url, timeout_s=10, tasks=["plan", "map"]))
        old = compute._client_identity
        compute._client_identity = lambda: dict(code_version="0000000000000000", config_hash=compute.config_hash())
        try:
            m, task = map_and_task()
            out, info = compute.plan(m, task)
        finally:
            compute._client_identity = old
        self.assertEqual(info["route"], "local")
        self.assertIn("version_mismatch", info["reason"])
        self.assertTrue(out["ok"], out["reasons"])


class SceneComputeTest(unittest.TestCase):
    """The scan's scene on the host (2026-12-17): the same build_run, the view images sent with the views."""

    def setUp(self):
        self.old = compute.settings
        self.addCleanup(setattr, compute, "settings", self.old)
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.run_dir = Path(self.tmp.name) / "scan"
        shutil.copytree(SCAN_FIXTURE, self.run_dir)

    def route(self, cfg):
        compute.settings = lambda: cfg

    def test_local_when_scene_is_not_in_tasks(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        self.route(dict(url=url, timeout_s=10, tasks=["plan", "map"]))
        scene, info = compute.scene(self.run_dir)
        self.assertEqual(info["route"], "local")
        self.assertTrue((self.run_dir / "scene.json").exists())
        self.assertTrue(scene["cubes"])

    def test_the_host_builds_the_same_scene(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        local, _ = compute.scene(self.run_dir)                # not configured -> here
        self.route(dict(url=url, timeout_s=10, tasks=["scene"]))
        remote, info = compute.scene(self.run_dir)
        self.assertEqual(info["route"], "remote", info)
        self.assertEqual([(c["map_cm"], c.get("category")) for c in remote["cubes"]],
                         [(c["map_cm"], c.get("category")) for c in local["cubes"]])
        self.assertTrue((self.run_dir / "scene.json").exists())
        filed = json.loads((self.run_dir / "scene.json").read_text(encoding="utf-8"))
        self.assertEqual(len(filed["cubes"]), len(remote["cubes"]))

    def test_a_dead_host_falls_back_to_local_scene(self):
        self.route(dict(url="http://127.0.0.1:9", timeout_s=1, tasks=["scene"]))
        scene, info = compute.scene(self.run_dir)
        self.assertEqual(info["route"], "local")
        self.assertIn("reason", info)
        self.assertTrue(scene["cubes"])


if __name__ == "__main__":
    unittest.main()
