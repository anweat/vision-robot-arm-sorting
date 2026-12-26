"""The hardware service and its client over real HTTP, with a simulated arm, a still picture and stand-in models."""
import json
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from hardware import camera as C, mic as MI, models as M, motion as MO, server as S   # noqa: E402
from hardware.client import Client, RemoteError   # noqa: E402

REST = [90, 105, 5, 5, 95, 30]


def fake_model(label):
    threads = set()

    def load():
        owner = threading.get_ident()

        def run(image, conf):
            assert threading.get_ident() == owner            # an NPU session must stay in the thread that made it
            threads.add(owner)
            return [dict(label=label, category="kitchen", conf=0.9, bbox=[10, 20, 60, 90])]
        return run, lambda image, found: 255 - image, dict(labels=[label], backend="fake")
    return load


def broken():
    raise RuntimeError("no NPU here")


class Short(MO.core.SimArm):
    """J2 stops 2 deg short of every command; J3 is blocked beyond `wall`."""
    short, wall, writes = 0, None, 0

    def write6(self, pose, duration_ms):
        self.writes += 1
        pose = list(pose)
        pose[1] -= self.short
        if self.wall is not None:
            pose[2] = min(pose[2], self.wall)
        self.pose = pose


class HardwareTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.arm = Short()
        self.camera = C.StillCamera(np.full((480, 640, 3), 40, np.uint8))
        self.control = MO.core.Controller(self.tmp.name, arm=self.arm, hardware=True, camera=self.camera)
        self.control.time_scale = 50
        self.closed = threading.Event()
        threading.Thread(target=S.poll, args=(self.control, self.closed), daemon=True).start()
        mic = MI.Mic("none")
        mic.device = None
        hw = S.Hardware(MO.Motion(self.control), self.camera,
                        M.Models(dict(blocks4=fake_model("kitchen"), official=fake_model("Fish_bone"), bad=broken)), mic, "test")
        self.server = S.Server(("127.0.0.1", 0), S.make_handler(hw))
        self.addCleanup(hw.speech.worker.shutdown)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        self.hw = Client(self.url)
        self.hw.frame()

    def tearDown(self):
        self.closed.set()
        self.camera.close()
        self.server.shutdown()
        self.server.server_close()
        self.tmp.cleanup()

    def fails(self, code, fn, *a, **kw):
        with self.assertRaises(RemoteError) as e:
            fn(*a, **kw)
        self.assertEqual(e.exception.code, code, e.exception)
        return e.exception

    def test_transcribe_reuses_thread_and_deletes_audio(self):
        wav = MI.to_wav(bytes(32000))
        owners, paths = [], []

        def infer(name):
            paths.append(Path(name))
            owners.append(threading.get_ident())
            self.assertEqual(paths[-1].read_bytes(), wav)
            return "开始分拣"

        def load():
            owners.append(threading.get_ident())
            return Mock(transcribe=infer)

        with patch("audio.asr.load", side_effect=load) as loader:
            for _ in range(2):
                self.assertEqual(self.hw.transcribe(wav)["text"], "开始分拣")
            loader.assert_called_once_with()
        self.assertEqual(len(set(owners)), 1)
        self.assertFalse(any(p.exists() for p in paths))

    def test_transcribe_unavailable_does_not_break_service(self):
        with patch("audio.asr.DEFAULT_DIR", Path(self.tmp.name)):
            self.fails("unavailable", self.hw.transcribe, MI.to_wav(bytes(32000)))
        self.assertEqual(self.hw.info()["node"], "test")
        self.assertTrue(self.hw.frame()["jpeg"])

    def test_transcribe_busy_does_not_block_info(self):
        started, release = threading.Event(), threading.Event()

        def infer(name):
            started.set()
            release.wait(5)
            return "完成"

        from concurrent.futures import ThreadPoolExecutor
        wav = MI.to_wav(bytes(32000))
        with patch("audio.asr.load", return_value=Mock(transcribe=infer)), ThreadPoolExecutor(1) as pool:
            pending = pool.submit(self.hw.transcribe, wav)
            try:
                self.assertTrue(started.wait(3))
                self.fails("busy", self.hw.transcribe, wav)
                self.assertEqual(self.hw.info()["node"], "test")
            finally:
                release.set()
            self.assertEqual(pending.result()["text"], "完成")

    def test_bad_wav_rejected_before_loading(self):
        wav = MI.to_wav(bytes(32000))
        with patch("audio.asr.load") as loader:
            for data in (b"", b"invalid", wav[:-2], MI.to_wav(bytes(32000), 8000), MI.to_wav(bytes(480000))):
                self.fails("bad_request", self.hw.transcribe, data)
            loader.assert_not_called()

    def test_transcribe_flow_dry_run_and_upload(self):
        from flow.actions import transcribe
        from flow.steps import Context
        hw = Mock()
        ctx = Context(None, hw=hw)
        transcribe(ctx)
        hw.record.assert_not_called()
        ctx.really = True
        hw.record.return_value = {"wav": b"sample"}
        hw.transcribe.return_value = {"text": "测试"}
        self.assertEqual(transcribe(ctx).data["text"], "测试")
        hw.transcribe.assert_called_once_with(b"sample")

    # ---- pictures and models
    def test_info_names_what_is_there(self):
        i = self.hw.info()
        self.assertEqual(i["protocol"], "1.0")
        self.assertEqual([m["name"] for m in i["models"]], ["blocks4", "official", "bad"])
        self.assertFalse(i["mic"]["available"])
        self.assertEqual(i["camera"]["size"], [640, 480])
        self.assertEqual(i["motion"]["limits_deg"]["5"], [60, 175])

    def test_frame_after_a_time_is_newer(self):
        t = time.time()
        self.assertGreater(self.hw.frame(after=t)["stamp"], t)

    def test_no_new_frame_is_stale(self):
        self.camera.close()
        time.sleep(0.1)
        with self.assertRaises(C.HardwareError) as e:
            self.camera.frame(after=time.time(), timeout_s=0.2)
        self.assertEqual(e.exception.code, "stale")

    def test_each_model_returns_results_and_its_picture(self):
        for name, label in (("blocks4", "kitchen"), ("official", "Fish_bone")):
            r = self.hw.detect(name)
            self.assertEqual(set(r["results"][0]), {"label", "category", "conf", "bbox"})
            self.assertEqual(r["results"][0]["label"], label)
            image = M.decode(r["jpeg"])
            self.assertEqual(image.shape, (480, 640, 3))
            self.assertAlmostEqual(float(image.mean()), 40, delta=3)
            self.assertIsNotNone(r["stamp"])

    def test_gesture_has_the_same_fields_and_says_what_it_looked_at(self):
        import gesture as G
        seen = []

        class Net:
            labels = G.DEFAULT_LABELS

            def classify(self, image):
                seen.append(image.shape)
                return dict(label="palm", confidence=0.9, probs=dict(fist=0, like=0, ok=0.1, palm=0.9))
        real, G.Gesture = G.Gesture, Net
        try:
            run, draw, about = M.MODELS["gesture"]()
        finally:
            G.Gesture = real
        image = np.zeros((480, 640, 3), np.uint8)
        row, = run(image, 0.6)
        self.assertEqual(seen, [(384, 512, 3)])
        self.assertEqual((row["label"], row["category"], row["conf"], row["bbox"]), ("palm", None, 0.9, [64, 48, 576, 432]))
        self.assertEqual(run(image, 0.95), [])
        self.assertEqual(draw(image, [row]).shape, image.shape)

    def test_picture_with_boxes_opens_directly(self):
        with urllib.request.urlopen(f"{self.url}/api/v1/models/blocks4/image") as r:
            self.assertEqual(r.headers["Content-Type"], "image/jpeg")
            self.assertAlmostEqual(float(M.decode(r.read()).mean()), 215, delta=3)     # the stand-in draw inverts

    def test_model_on_a_given_picture(self):
        jpeg = C.Frame(np.full((100, 200, 3), 200, np.uint8), 0, 0).jpeg
        r = self.hw.detect("blocks4", image=jpeg)
        self.assertEqual(r["jpeg"], jpeg)
        self.assertEqual((r["size"], r["stamp"]), ([200, 100], None))
        self.fails("bad_request", self.hw.detect, "blocks4", image=b"not a picture")

    def test_missing_model_does_not_stop_the_others(self):
        self.assertIn("no NPU here", self.fails("unavailable", self.hw.detect, "bad").message)
        self.fails("not_found", self.hw.detect, "nope")
        self.hw.detect("official")

    def test_mic_unavailable(self):
        self.fails("unavailable", self.hw.record, 1)

    def test_precise_reads_without_moving(self):
        r = self.hw.precise()
        self.assertEqual(len(r["precise"]), 6)
        self.assertFalse(r["raw"])              # the stand-in arm has no raw-position read
        self.assertEqual(self.arm.writes, 0)

    def test_touch_needs_the_lease_and_checked_fields(self):
        self.fails("lease_lost", self.hw.json, "motion/touch", dict(owner="nobody"))
        with self.hw.control("t") as arm:
            self.fails("bad_request", arm.touch, step_mm="coarse")
            self.fails("bad_request", arm.touch, lock_j2="yes")
            self.fails("bad_request", arm.touch, nonsense=1)
        self.assertEqual(self.arm.writes, 0)

    def test_wav_and_level(self):
        pcm = (np.sin(np.arange(16000) / 5) * 16384).astype("<i2").tobytes()
        self.assertAlmostEqual(MI.level_db(pcm)["peak_db"], -6, delta=0.2)
        self.assertEqual(MI.to_wav(pcm)[:4], b"RIFF")

    # ---- who may call
    def test_only_loopback_names_and_marked_posts(self):
        for headers, path, data in (({"Host": "evil.example:8766"}, "info", None), ({}, "motion/stop", b"{}")):
            req = urllib.request.Request(f"{self.url}/api/v1/{path}", data=data, headers=headers)
            with self.assertRaises(urllib.error.HTTPError) as e:
                urllib.request.urlopen(req)
            self.assertEqual(e.exception.code, 400)
        req = urllib.request.Request(f"{self.url}/api/v1/info", headers={"Host": "localhost:18766"})   # another port: ssh -L
        self.assertEqual(urllib.request.urlopen(req).status, 200)

    # ---- motion
    def test_move_and_speed_only_for_this_move(self):
        before = self.control.speed
        with self.hw.control("t") as arm:
            r = arm.move([[90, 95, 10, 5, 95, None], [90, 90, 10, 5, 95, None]], stops=[0], speed_deg_s=30, start_deg=REST)
        self.assertEqual(r["state"], "done")
        self.assertEqual(r["reached_deg"], [[90, 95, 10, 5, 95, 30], [90, 90, 10, 5, 95, 30]])
        self.assertGreater(r["timing"]["segments"], 0)
        self.assertEqual(self.control.speed, before)
        self.assertIsNone(self.hw.state()["lease"])

    def test_same_request_moves_once(self):
        with self.hw.control("t") as arm:
            a = arm.move([[80, 105, 5, 5, 95, None]], request_id="once")
            n = self.arm.writes
            b = arm.move([[80, 105, 5, 5, 95, None]], request_id="once")
            self.assertEqual(a["id"], b["id"])
            self.assertEqual(self.arm.writes, n)
            self.fails("bad_request", arm.move, [[70, 105, 5, 5, 95, None]], request_id="once")

    def test_gripper(self):
        with self.hw.control("t") as arm:
            self.assertEqual(arm.gripper("grip")["grip"], "empty")      # the simulated jaw closes fully
            self.assertEqual(arm.run(j6_deg=40)["reached_deg"][-1][5], 40)
            self.fails("bad_request", arm.gripper, "squeeze")

    def test_refusals_move_nothing(self):
        with self.hw.control("t") as arm:
            self.fails("start_mismatch", arm.move, [[90, 100, 5, 5, 95, None]], start_deg=[60] + REST[1:])
            self.fails("limit", arm.move, [[90, 105, 5, 5, 300, None]])
            self.fails("limit", arm.move, [[None, None, None, None, 182, None]])     # it stalls at 174 (2026-12-03)
            self.fails("bad_request", arm.run, waypoints_deg=[REST], gripper="open")
            self.fails("bad_request", arm.run, gripper="open", speeed=3)
        body = dict(request_id="x", owner="nobody", waypoints_deg=[[80, None, None, None, None, None]])
        self.fails("lease_lost", self.hw.json, "motion/run", body)
        self.assertEqual(self.arm.writes, 0)

    def test_dry_checks_without_lease_or_motion(self):
        r = self.hw.json("motion/run", dict(request_id="d", waypoints_deg=[[60, 105, 5, 5, 95, None]], dry=True))
        self.assertGreater(r["segments"], 1)
        self.assertEqual(self.arm.writes, 0)

    def test_folded_arm_past_the_write_range_can_move(self):
        self.arm.pose = [93, 180, -5, -2, 91, 78]               # 2026-12-10 readback, folded
        time.sleep(0.5)
        real = self.arm.write6
        self.arm.write6 = lambda q, ms: real(q, ms) if max(q[:4]) <= 180 else self.fail(f"the servo call refuses {q}")
        with self.hw.control("t") as arm:
            self.arm.pose[1] = 181                              # the readback flickers after the service looked
            r = arm.move([[96, None, None, None, None, None]])
        self.assertEqual(r["reached_deg"][-1], [96, 180, -5, -2, 91, 78])

    def test_second_client_is_refused_until_takeover(self):
        with self.hw.control("a"):
            self.fails("lease_held", self.hw.control("b").__enter__)
            s = self.hw.json("motion/lease", dict(owner="c", action="takeover"))
            self.assertEqual(s["lease"], "c")

    def test_settle_corrects_a_joint_that_stops_short(self):
        self.arm.short = 2
        with self.hw.control("t") as arm:
            r = arm.move([[90, 95, 5, 5, 95, None]], settle=dict(threshold_deg=1.5, extra_deg=3, tries=2))
        self.assertEqual(r["settle"], [dict(sent_deg=[90, 97, 5, 5, 95], readback_deg=[90, 95, 5, 5, 95, 30])])
        self.assertEqual(r["reached_deg"][-1][1], 95)

    def test_resistance_stops_at_the_readback(self):
        self.arm.wall = 12
        with self.hw.control("t") as arm:
            e = self.fails("stalled", arm.move, [[90, 105, 60, 5, 95, None]])
            self.assertEqual(e.detail["run"]["state"], "failed")
            self.assertEqual(self.arm.pose[2], 12)
            self.fails("lease_lost", arm.move, [[90, 105, 5, 5, 95, None]])     # a stall gives control back
            time.sleep(0.4)
            arm.claim()
            arm.move([[90, 105, 5, 5, 95, None]])

    def _long_move(self, then):
        """Start a move of many slow segments, do `then`, return the finished record."""
        self.control.time_scale = 1        # the lease runs on real time: faster, the arm is nearly there when it ends
        arm = self.hw.control("t")
        arm.__enter__()
        r = self.hw.json("motion/run", dict(request_id="long", owner=arm.owner, speed_deg_s=10,
                                            waypoints_deg=[[30, 105, 5, 5, 95, None]]))
        self.assertEqual(r["state"], "running")
        time.sleep(0.5)
        then(arm)
        r = self.hw.json("motion/run/long?wait_s=20")
        arm.closed.set()
        return r

    def test_stop_from_anyone(self):
        r = self._long_move(lambda arm: self.hw.stop())
        self.assertEqual(r["state"], "stopped")
        self.assertGreater(self.arm.pose[0], 40)

    def test_lost_client_stops_the_arm(self):
        r = self._long_move(lambda arm: arm.closed.set())        # no more heartbeats, no goodbye
        self.assertEqual((r["state"], r["error"]["code"]), ("failed", "lease_lost"))
        self.assertGreater(self.arm.pose[0], 40)

    def test_busy(self):
        self._long_move(lambda arm: self.fails("busy", self.hw.json, "motion/run", dict(
            request_id="other", owner=arm.owner, waypoints_deg=[REST])) and self.hw.stop())

    def test_no_picture_no_motion(self):
        self.camera.close()
        time.sleep(0.1)
        self.camera.latest.stamp -= 10
        with self.hw.control("t") as arm:
            self.fails("stale", arm.move, [[80, 105, 5, 5, 95, None]])
        self.assertEqual(self.arm.writes, 0)

    def test_wait_still_gives_a_time_for_the_next_frame(self):
        s = self.hw.wait_still(settle_s=0.4)
        self.assertGreater(self.hw.frame(after=s["t"])["stamp"], s["t"])


if __name__ == "__main__":
    unittest.main()
