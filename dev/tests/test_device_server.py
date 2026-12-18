"""The hardware service on the simulator (doc 55 仿1): the same `/api/v1/` as the board, over the rendered world.

The board's `app/tests/test_hardware.py` runs the service over a stand-in arm; this runs the same service over
`dev/sim/device_server.py`, so a client that works here works against the board. Needs numpy and OpenCV.
"""
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
for sub in ("teleop", "spatial", "vision", "sim", "tools"):
    sys.path.insert(0, str(ROOT / "dev" / sub))
    sys.path.insert(0, str(ROOT / "app" / "src" / sub))
sys.path.insert(0, str(ROOT / "app" / "src"))
try:
    import world as W
    import device_server as D
    from hardware import HardwareError
    from hardware import models as M
    from hardware.client import Client, RemoteError
    READY = (W.FACES_DIR / "index.json").exists()
except ImportError:
    READY = False

REST = [90, 105, 5, 5, 95, 30]


def fake_model(label):
    def load():
        return (lambda image, conf: [dict(label=label, category="kitchen", conf=0.9, bbox=[10, 20, 60, 90])],
                lambda image, found: 255 - image, dict(labels=[label], backend="fake"))
    return load


@unittest.skipUnless(READY, "needs numpy, OpenCV and data/reference/block_faces")
class DeviceServerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        hw, self.camera, self.control, self.closed = D.build(
            Path(self.tmp.name), blocks=2, seed=1, speed=50, models=M.Models(dict(blocks4=fake_model("kitchen"))))
        self.server = D.S.Server(("127.0.0.1", 0), D.S.make_handler(hw))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.hw = Client(self.url)
        self.hw.frame()

    def tearDown(self):
        self.closed.set()
        self.camera.close()
        self.control.stop()
        self.server.shutdown()
        self.server.server_close()
        self.tmp.cleanup()

    def fails(self, code, fn, *a, **kw):
        with self.assertRaises(RemoteError) as e:
            fn(*a, **kw)
        self.assertEqual(e.exception.code, code, e.exception)

    def test_info_is_the_board_service_on_the_simulator(self):
        i = self.hw.info()
        self.assertEqual((i["node"], i["protocol"]), ("sim", "1.0"))
        self.assertTrue(i["camera"]["simulated"])
        self.assertEqual(i["motion"]["kind"], "simulation")
        self.assertEqual(i["motion"]["limits_deg"]["5"], [90, 175])

    def test_a_frame_is_newer_than_the_time_asked(self):
        t = time.time()
        self.assertGreater(self.hw.frame(after=t)["stamp"], t)

    def test_the_arm_moves_and_the_world_follows(self):
        with self.hw.control("t") as arm:
            r = arm.move([[90, 110, 5, 5, 95, None]], speed_deg_s=30)
        self.assertEqual(r["state"], "done")
        self.assertEqual(self.hw.state()["readback_deg"][:5], [90, 110, 5, 5, 95])
        self.assertEqual(self.control.arm.pose[:5], [90, 110, 5, 5, 95])       # the pose the renderer reads

    def test_same_request_moves_once(self):
        with self.hw.control("t") as arm:
            a = arm.move([[80, 105, 5, 5, 95, None]], request_id="once")
            b = arm.move([[80, 105, 5, 5, 95, None]], request_id="once")
        self.assertEqual(a["id"], b["id"])

    def test_dry_moves_nothing(self):
        before = self.hw.state()["readback_deg"]
        r = self.hw.json("motion/run", dict(request_id="d", waypoints_deg=[[60, 105, 5, 5, 95, None]], dry=True))
        self.assertGreater(r["segments"], 1)
        self.assertEqual(self.hw.state()["readback_deg"], before)

    def test_a_model_the_simulator_lacks_is_not_found(self):
        self.fails("not_found", self.hw.detect, "gesture")     # only blocks4 is loaded here

    def test_mic_is_unavailable(self):
        self.fails("unavailable", self.hw.record, 1)

    def test_a_microphone_on_the_host_stays_out_of_the_simulation(self):
        """doc 55 仿1: on a machine that has a microphone (the board) the simulator must neither look for it nor
        record it -- `unavailable`, as on a machine without one."""
        def arecord(*a, **kw):
            return SimpleNamespace(stdout="card 0: Camera [USB Camera], device 0: USB Audio [USB Audio]\n")
        with mock.patch.object(D.MI.shutil, "which", return_value="/usr/bin/arecord"), \
                mock.patch.object(D.MI.subprocess, "run", side_effect=arecord), \
                mock.patch.object(D.MI.Mic, "_find", side_effect=AssertionError("仿真探测了宿主机麦克风")):
            hw, camera, control, closed = D.build(
                Path(self.tmp.name) / "mic", blocks=1, seed=1, speed=50,
                models=M.Models(dict(blocks4=fake_model("kitchen"))))
        try:
            self.assertFalse(hw.mic.info()["available"])
            with self.assertRaises(HardwareError) as e:
                hw.mic.record(1)
            self.assertEqual(e.exception.code, "unavailable")
        finally:
            closed.set()
            camera.close()
            control.stop()

    def test_detect_returns_results_and_its_picture(self):
        r = self.hw.detect("blocks4")
        self.assertEqual(r["results"][0]["label"], "kitchen")
        self.assertIsNotNone(r["stamp"])

    def test_refusals_move_nothing(self):
        before = self.hw.state()["readback_deg"]
        with self.hw.control("t") as arm:
            self.fails("start_mismatch", arm.move, [[90, 100, 5, 5, 95, None]], start_deg=[60] + REST[1:])
            self.fails("limit", arm.move, [[90, 105, 5, 5, 300, None]])
        self.assertEqual(self.hw.state()["readback_deg"], before)


class FaultTest(unittest.TestCase):
    """doc 55 仿3: each fault can be switched on alone, and the presets carry doc 05's measured values."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.world = W.World(1)
        self.arm = W.WorldArm(self.world)

    def tearDown(self):
        self.tmp.cleanup()

    def test_a_fault_can_be_switched_on_alone(self):
        self.world.set_faults(stop_short_deg=1.0)
        self.assertEqual(self.world.fault_state(), {"grip_miss": 0.0, "stop_short_deg": 1.0})
        self.world.set_faults(pose_jitter_deg=[1.2] * 5, stop_short_deg=0.0)
        self.assertEqual(self.world.fault_state()["pose_jitter_deg"], [1.2] * 5)
        self.assertNotIn("stop_short_deg", self.world.fault_state())

    def test_the_measured_preset_matches_doc_05(self):
        self.world.set_faults(**W.MEASURED_FAULTS)
        st = self.world.fault_state()
        self.assertEqual(st["stop_short_deg"], 1.0)
        self.assertEqual(st["pose_jitter_deg"], [1.2] * 5)
        self.assertEqual(st["servo_bias_deg"], [0.1] * 5)

    def test_the_base_preset_only_moves_joint_one(self):
        self.world.set_faults(**W.BASE_FAULTS)
        self.assertEqual(self.world.fault_state()["servo_bias_deg"], [1.0, 0.0, 0.0, 0.0, 0.0])

    def test_an_out_of_range_value_is_refused(self):
        with self.assertRaises(ValueError):
            self.world.set_faults(stop_short_deg=-1.0)
        with self.assertRaises(ValueError):
            self.world.set_faults(grip_miss=1.5)



if __name__ == "__main__":
    unittest.main()
