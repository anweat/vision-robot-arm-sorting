"""观察（src/flow/observe.py）：脚本的读取与离线核对、走到视角、拍照顺序、断线和异常的去处。

拍照顺序（docs/current/54 §3.4）：确认静止 -> 取这之后的检测和画面 -> 再确认没动，动了重拍。
全部对假硬件服务（hardware/server.py，仿真臂 + 静止画面 + 假模型），不碰真机械臂。
"""
import json
import sys
import tempfile
import threading
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import observe as OB  # noqa: E402
from flow.stages import OBSERVE  # noqa: E402
from hardware import camera as C, mic as MI, models as M, motion as MO, server as S  # noqa: E402
from hardware.client import Client, RemoteError  # noqa: E402

# 2026-12-03（R02 实机）：side 视角 [40, 90, 30, 0] 拍到桌面和线缆孔，改成 [65, 95, 25, 0]（app/config/observe/field.yaml）
OLD_FIELD = [[100, 125, 0, 0], [70, 125, 0, 0], [110, 105, 15, 0], [80, 120, 0, 0], [65, 95, 25, 0],
             [62, 106, 5, 0], [90, 105, 5, 0], [118, 106, 5, 0]]
VIEW = dict(pose=[95, 120, 5, 0], settle_s=0.05, board=False)
TWO_VIEWS = dict(name="two", settle_s=0.05, board=False,
                 views=[dict(pose=[95, 120, 5, 0]), dict(pose=[80, 120, 5, 0])])


class ScriptTest(unittest.TestCase):
    def test_the_field_script_is_the_old_scan(self):
        sc = OB.load("field")
        self.assertEqual([v["pose"] for v in sc["views"]], OLD_FIELD)
        self.assertEqual(sc["on_blocked"], "skip")
        self.assertTrue(all(v["board"] for v in sc["views"]))
        self.assertEqual(OB.scan_poses(), OLD_FIELD)

    def test_every_script_in_the_folder_loads_and_its_poses_pass_offline(self):
        for name in OB.names():
            rows = OB.check(name)
            self.assertTrue(all(r["ok"] for r in rows), (name, [r for r in rows if not r["ok"]]))

    def test_shape_problems_are_named(self):
        bad = OB.problems(dict(views=[dict(pose=[1, 2, 3])], on_blocked="later", colour=1))
        self.assertTrue(any("pose" in b for b in bad))
        self.assertTrue(any("on_blocked" in b for b in bad))
        self.assertTrue(any("colour" in b for b in bad))
        with self.assertRaises(ValueError):
            OB.load(dict(views=[]))

    def test_a_view_can_override_the_defaults_and_carry_its_own_keys(self):
        sc = OB.load(dict(name="t", settle_s=0.5, views=[dict(pose=[90, 105, 5, 5]),
                                                        dict(pose=[90, 105, 5, 5, 120], settle_s=1.2, bin=2)]))
        self.assertEqual([v["settle_s"] for v in sc["views"]], [0.5, 1.2])
        self.assertEqual(OB.command(sc["views"][1]), [90, 105, 5, 5, 120])
        self.assertEqual(sc["views"][1]["bin"], 2)
        self.assertEqual(OB.command(sc["views"][0]), [90, 105, 5, 5, OB.roll_zero()])

    def test_a_path_through_the_platform_is_refused_offline(self):
        rows = OB.check(dict(views=[dict(pose=[90, 40, 10, 10])]))
        self.assertFalse(rows[0]["ok"])


class Fake:
    """假硬件服务：仿真臂、静止画面、两个假模型；`on_detect` 可以在模型跑的时候动一下回读。"""

    def __init__(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.arm = MO.core.SimArm()
        self.camera = C.StillCamera(np.full((480, 640, 3), 40, np.uint8))
        self.control = MO.core.Controller(self.tmp.name, arm=self.arm, hardware=True, camera=self.camera)
        self.control.time_scale = 50
        self.control.refresh()
        self.closed = threading.Event()
        threading.Thread(target=S.poll, args=(self.control, self.closed), daemon=True).start()
        self.on_detect = None
        mic = MI.Mic("none")
        mic.device = None
        hw = S.Hardware(MO.Motion(self.control), self.camera,
                        M.Models(dict(blocks4=self._model("kitchen"), official=self._model("Fish_bone"))), mic, "test")
        self.server = S.Server(("127.0.0.1", 0), S.make_handler(hw))
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.client = Client(self.url)

    def _model(self, label):
        def load():
            def run(image, conf):
                if self.on_detect is not None:
                    self.on_detect()
                return [dict(label=label, category="kitchen", conf=0.9, bbox=[10, 20, 60, 90])]
            return run, lambda image, found: image, dict(labels=[label], backend="fake")
        return load

    def jitter(self, deg=5):
        """回读动一下：模拟「拍照时手臂还在动」。"""
        with self.control.gate:
            self.control.pose = [self.control.pose[0] + deg, *self.control.pose[1:]]
        self.arm.pose = list(self.control.pose)

    def readback(self):
        return self.client.state()["readback_deg"]

    def close(self):
        self.closed.set()
        self.camera.close()
        self.server.shutdown()
        self.server.server_close()
        self.tmp.cleanup()


class Drops(Client):
    """网线掉了以后每次请求都是 offline（和 client.py 对连不上的处理一样）。"""
    down = False

    def call(self, path, body=None, timeout=40):
        if self.down:
            raise RemoteError("offline", "连不上（测试：网线掉了）")
        return super().call(path, body, timeout)


class ShotTest(unittest.TestCase):
    def setUp(self):
        self.fake = Fake()
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.fake.close()
        self.tmp.cleanup()

    def views(self):
        return json.loads((self.dir / "views.json").read_text(encoding="utf-8"))

    def test_a_picture_brings_the_detections_of_that_same_picture(self):
        OB.visit(dict(name="one", views=[VIEW]), self.dir, hw=self.fake.client)
        row, = self.views()
        self.assertEqual(row["image"], "view_00.jpg")
        self.assertEqual(row["size"], [640, 480])
        self.assertEqual([(d["label"], d["conf"]) for d in row["detections"]], [("kitchen", 0.9)])
        self.assertEqual(len(row["readback"]), 6)          # 拍的时候的回读，随视角一起存下来
        self.assertGreaterEqual(row["attempts"], 1)
        self.assertTrue((self.dir / "view_00.jpg").exists())

    def test_the_script_can_ask_for_the_official_model_on_the_same_picture(self):
        OB.visit(dict(name="one", views=[dict(VIEW, board=True)]), self.dir, hw=self.fake.client)
        row, = self.views()
        self.assertEqual([d["label"] for d in row["official"]], ["Fish_bone"])

    def test_a_picture_taken_while_the_arm_moved_is_retaken(self):
        self.fake.on_detect = lambda: (setattr(self.fake, "on_detect", None), self.fake.jitter())
        OB.visit(dict(name="one", views=[VIEW]), self.dir, hw=self.fake.client)
        row, = self.views()
        self.assertEqual(row["attempts"], 2)               # 第一张时臂动了，没用它
        self.assertEqual(row["readback"][0], self.fake.readback()[0])

    def test_an_arm_that_never_holds_still_is_an_error(self):
        self.fake.on_detect = self.fake.jitter
        with self.assertRaises(RuntimeError) as e:
            OB.visit(dict(name="one", views=[VIEW]), self.dir, hw=self.fake.client)
        self.assertIn("都动了", str(e.exception))          # a local retry that ran out, not a remote code
        self.assertFalse((self.dir / "views.json").exists())

    def test_a_dropped_link_stops_the_scan(self):
        client = Drops(self.fake.url)

        def drop_on_second_detect():
            self.detects = getattr(self, "detects", 0) + 1
            if self.detects == 2:                          # 第二张之前网线掉了
                client.down = True
        self.fake.on_detect = drop_on_second_detect
        with self.assertRaises(RemoteError) as e:
            OB.visit(TWO_VIEWS, self.dir, hw=client)
        self.assertEqual(e.exception.code, "offline")
        self.assertEqual(len(self.views()), 1)             # 断线前拍到的那一张留着
        self.assertEqual(sorted(p.name for p in self.dir.glob("*.jpg")), ["view_00.jpg"])

    def test_after_an_error_the_arm_goes_back_to_the_observe_pose(self):
        # J5 送到 182 会停在 174（2026-12-03）：这个视角服务端直接拒了，臂不该留在上一个视角
        with self.assertRaises(RemoteError) as e:
            OB.visit(dict(name="bad", settle_s=0.05, views=[dict(pose=[95, 120, 5, 0]),
                                                            dict(pose=[80, 120, 5, 0, 190])]),
                     self.dir, hw=self.fake.client)
        self.assertEqual(e.exception.code, "limit")
        self.assertEqual(len(self.views()), 1)
        self.assertLessEqual(max(abs(a - b) for a, b in zip(self.fake.readback()[:4], OBSERVE)), 2)

    def test_ctrl_c_leaves_the_arm_where_it_is(self):
        def interrupt():
            raise KeyboardInterrupt
        real, OB.shot = OB.shot, lambda *a, **k: interrupt()
        try:
            with self.assertRaises(KeyboardInterrupt):
                OB.visit(TWO_VIEWS, self.dir, hw=self.fake.client)
        finally:
            OB.shot = real
        self.assertLessEqual(max(abs(a - b) for a, b in zip(self.fake.readback()[:4], [95, 120, 5, 0])), 2)

    def test_a_script_can_end_at_the_observe_pose(self):
        OB.visit(dict(name="one", settle_s=0.05, board=False, end="observe", views=[dict(pose=[95, 120, 5, 0])]),
                 self.dir, hw=self.fake.client)
        self.assertEqual(len(self.views()), 1)
        self.assertLessEqual(max(abs(a - b) for a, b in zip(self.fake.readback()[:4], OBSERVE)), 2)

    def test_the_views_carry_their_detections_so_the_computing_side_runs_no_model(self):
        from perception import blocks as PB
        from perception.scan import Scan
        OB.visit(dict(name="one", views=[dict(VIEW, board=True)]), self.dir, hw=self.fake.client)

        class Boom:
            def detect(self, image, conf=0.25):
                raise AssertionError("这里不该再跑模型：视角已经带着检测结果")
        found = PB.detections(Scan(self.dir), 0, 0.25, detector=Boom())
        self.assertEqual([(d["label"], d["conf"]) for d in found], [("kitchen", 0.9)])


if __name__ == "__main__":
    unittest.main()
