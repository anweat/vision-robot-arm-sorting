"""Flow scripts v2 (docs/current/35): the capability table, the checker with paths, the shared
script store, the new console actions in the orchestrator (repeat, path on step events, refusing an
unavailable capability before anything moves), and the gateway's /api/scripts endpoints.

    python3 tests/test_script.py          (the orchestrator part needs numpy: uv run --with numpy ...)
"""
import json
import sys
import tempfile
import threading
import unittest
import unittest.mock
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "tools"))
sys.path.insert(0, str(ROOT / "src" / "web"))

from flow import script as FS                 # noqa: E402
from flow.capabilities import CAPABILITIES, catalog  # noqa: E402
import log_contract as L                      # noqa: E402

try:
    import numpy  # noqa: F401
    from flow import orchestrator as O        # noqa: E402
    from flow import steps as SP              # noqa: E402
    from flow.session import FlowSession      # noqa: E402
except ImportError:                           # the checker and the gateway parts run without numpy
    O = None


class CheckTest(unittest.TestCase):
    def test_shipped_scripts_have_no_errors(self):
        for p in sorted((ROOT / "config" / "flows").glob("*.yaml")):
            c = FS.check_text(p.read_text(encoding="utf-8"))
            self.assertTrue(c["ok"], (p.name, c["errors"]))
        c = FS.check_text((ROOT / "config" / "flows" / "ready_signal.yaml").read_text(encoding="utf-8"))
        self.assertFalse(c["runnable"])
        self.assertEqual(c["unavailable"], ["say"])

    def test_problems_point_at_their_line(self):
        c = FS.check(dict(steps=[dict(step="scan"),
                                 dict(for_each="blocks", do=[dict(step="gripper", **{"with": dict(action="squeeze")}),
                                                             dict(step="wait", on_result=dict(done=[dict(record="nope")]))]),
                                 dict(step="speed", **{"with": dict(value=99)})]))
        paths = {e["path"]: e["message"] for e in c["errors"]}
        self.assertIn("steps[1].do[0].with.action", paths)
        self.assertIn("steps[1].do[1].on_result.done[0]", paths)
        self.assertIn("steps[2].with.value", paths)
        self.assertFalse(c["ok"])

    def test_warnings_do_not_block(self):
        c = FS.check(dict(steps=[dict(step="scan", **{"with": dict(colour=1)}, on_result=dict(teleported=[]))]))
        self.assertTrue(c["ok"])
        self.assertEqual({w["path"] for w in c["warnings"]}, {"steps[0].with.colour", "steps[0].on_result.teleported"})

    def test_required_param(self):
        c = FS.check(dict(steps=[dict(step="notify")]))
        self.assertEqual(c["errors"][0]["path"], "steps[0].with.text")

    def test_catalog_is_json_and_complete(self):
        cat = json.loads(json.dumps(catalog()))
        for name, cap in cat["capabilities"].items():
            self.assertIn(cap["status"], cat["statuses"], name)
            self.assertTrue(set(cap["success"]) <= set(cap["results"]), name)
            if cap["status"] != "ready":
                self.assertTrue(cap.get("needs"), name)

    def test_parse_errors_are_reported_not_raised(self):
        c = FS.check_text("steps:\n  - step: scan\n   with: {}\n")
        self.assertFalse(c["ok"])
        self.assertIn("解析失败", c["errors"][0]["message"])


class StoreTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        d = Path(self.tmp.name)
        (d / "builtin").mkdir()
        (d / "builtin" / "sort.yaml").write_text("name: sort\nsteps:\n  - step: home\n", encoding="utf-8")
        self.store = FS.Store(d / "builtin", d / "saved")

    def test_save_conflict_delete(self):
        with self.assertRaises(ValueError):
            self.store.save("sort", "steps:\n  - step: home\n")              # builtin is read-only
        with self.assertRaises(ValueError):
            self.store.save("Bad Name", "steps:\n  - step: home\n")
        with self.assertRaises(ValueError):
            self.store.save("x", "steps:\n  - step: dance\n")                  # errors are not saved
        got = self.store.save("x", "title: X\nsteps:\n  - step: home\n")
        self.assertEqual(got["check"]["uses"], ["home"])
        self.store.save("x", "title: X2\nsteps:\n  - step: home\n", base_rev=got["rev"])
        with self.assertRaises(FS.ConflictError) as cm:                      # someone saved in between
            self.store.save("x", "title: X3\nsteps:\n  - step: home\n", base_rev=got["rev"])
        self.assertIn("X2", cm.exception.current["text"])
        names = [(s["name"], s["builtin"], s["title"]) for s in self.store.list()]
        self.assertEqual(names, [("sort", True, "sort"), ("x", False, "X2")])
        self.assertTrue(self.store.delete("x"))
        self.assertFalse(self.store.delete("x"))
        with self.assertRaises(ValueError):
            self.store.delete("sort")


class Arm:
    """Enough of a console for the plain actions."""

    def __init__(self, gestures=()):
        self.calls, self.gestures = [], list(gestures)

    def goto(self, named=None, pose=None):
        self.calls.append(("goto", named or pose))

    def signal(self, path, body):
        self.calls.append((path, body))

    def gripper(self, action, j6):
        self.calls.append(("gripper", action))

    def grip_result(self):
        return "empty"

    def speed(self, v):
        self.calls.append(("speed", v))

    def interact(self):
        return dict(recent=[dict(id=i + 1, source="gesture", input=g, status="rejected") for i, g in enumerate(self.gestures)])


@unittest.skipIf(O is None, "needs numpy (the orchestrator imports the planner)")
class RunTest(unittest.TestCase):
    def run_script(self, script, arm):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        events = []
        ctx = SP.Context(sess=FlowSession(Path(tmp.name) / "s"), backend=lambda: arm,
                         sink=lambda e, **f: events.append(dict(event=e, **f)))
        O.validate(script)
        return O.Runner(ctx, script).run(), events

    def test_every_capability_has_an_implementation(self):
        self.assertEqual(set(CAPABILITIES), set(O.STEPS))

    def test_gripper_check_runs_and_steps_carry_paths(self):
        script = O.load_script(ROOT / "config" / "flows" / "gripper_check.yaml")
        arm = Arm()
        out, events = self.run_script(script, arm)
        self.assertEqual(out["state"], "done", out)
        self.assertEqual(arm.calls, [("goto", "observe_v1"), ("gripper", "open"), ("gripper", "grip"), ("gripper", "open")])
        done = [(e["path"], e["result"]) for e in events if e["event"] == "step" and e["state"] != "started" and e["step"] != "flow"]
        self.assertEqual(done[3], ("steps[3]", "empty"))
        for e in events:
            if e["event"] in L.EVENTS:
                self.assertEqual(L.validate(dict(t=1.0, **{k: v for k, v in e.items() if v is not None})), [], e)

    def test_gripper_check_stops_when_the_gripper_servo_does_not_move(self):
        """2026-12-03 实机：J6 锁死（not_closed），自检却报「已合拢」整轮通过。"""
        script = O.load_script(ROOT / "config" / "flows" / "gripper_check.yaml")
        arm = Arm()
        arm.grip_result = lambda: "not_closed"
        out, events = self.run_script(script, arm)
        self.assertNotEqual(out["state"], "done", out)
        grip = [e for e in events if e["event"] == "step" and e["step"] == "gripper" and e["state"] != "started"][-1]
        self.assertEqual(grip["result"], "failed")

    def test_repeat_and_wait_gesture(self):
        script = dict(steps=[dict(repeat=dict(times=3, do=[dict(step="speed", **{"with": dict(value=10)})])),
                             dict(step="wait_gesture", **{"with": dict(label="ok", timeout_s=1)},
                                  on_result=dict(timeout=[dict(stop="没等到")]))])
        arm = Arm(gestures=["palm"])
        out, events = self.run_script(script, arm)
        self.assertEqual(out["state"], "stopped")
        self.assertEqual(out["reason"], "没等到")
        self.assertEqual(arm.calls, [("speed", 10)] * 3)
        paths = [e["path"] for e in events if e["event"] == "step" and e["step"] == "speed" and e["state"] == "done"]
        self.assertEqual(paths, ["steps[0].repeat.do[0]"] * 3)

    def test_unavailable_capability_is_refused_before_anything_moves(self):
        script = dict(steps=[dict(step="gripper", **{"with": dict(action="open")}), dict(step="say", **{"with": dict(text="好")})])
        arm = Arm()
        out, _ = self.run_script(script, arm)
        self.assertEqual(out["state"], "stopped")
        self.assertIn("say", out["reason"])
        self.assertEqual(arm.calls, [])

    def test_dance_is_joints_and_light(self):
        out, _ = self.run_script(O.load_script(ROOT / "config" / "flows" / "dance.yaml"), arm := Arm())
        self.assertEqual(out["state"], "done", out)
        self.assertEqual(arm.calls[0], ("/api/led", dict(colour="blue")))
        poses = [c[1] for c in arm.calls if c[0] == "goto"]
        self.assertEqual(len(poses), 20)
        self.assertEqual(poses[-1], [90, 105, 5, 5, None, None])
        self.assertTrue(all(p[4] is None for p in poses))                       # J5 stays where it is
        self.assertEqual({p[5] for p in poses}, {None, 90, 125})                # an empty jaw is shut at 132
        self.assertEqual(arm.calls[-1], ("/api/led", dict(colour="off")))

    def test_the_gripper_of_a_pose_reaches_the_hardware(self):
        from flow import execute as EX
        sent = []
        backend = EX.Hardware.__new__(EX.Hardware)
        backend._run = lambda body: sent.append(body["waypoints_deg"]) or {}
        backend.move([90, 90, 90, 20, None, 150])
        backend.move([90, 105, 5, 5, 92])
        self.assertEqual(sent, [[[90, 90, 90, 20, None, 150]], [[90, 105, 5, 5, 92, None]]])

    def test_only_the_dance_moves_without_reading_back_on_the_way(self):
        from flow import actions as AC
        asked = []
        class Backend:
            def move(self, pose, **how):
                asked.append(how)
        with unittest.mock.patch.object(AC, "arm_backend", lambda ctx: (Backend(), False)):
            AC.joints(None, [90] * 6)
            AC.joints(SimpleNamespace(speed=35.0), [90] * 6, direct=True)
        self.assertEqual(asked, [{}, dict(readback_at_stops=True, speed_deg_s=35.0)])
        for p in sorted((ROOT / "config" / "flows").glob("*.yaml")):
            self.assertEqual("direct: true" in p.read_text(encoding="utf-8"), p.name == "dance.yaml", p.name)

    def test_resistance_is_logged_as_stall(self):
        class Stuck(Arm):
            def goto(self, named=None, pose=None):
                raise RuntimeError("遇到阻力或偏差，已停在当前读回位置：servo 3: expected 40.0, read 46.0")
        script = dict(steps=[dict(step="pose", **{"with": dict(named="gesture_view")})])
        out, events = self.run_script(script, Stuck())
        stall = [e for e in events if e["event"] == "stall"]
        self.assertEqual((stall[0]["joint"], stall[0]["expected"], stall[0]["readback"], stall[0]["where"]), (3, 40.0, 46.0, "pose"))
        self.assertEqual(L.validate(dict(t=1.0, **stall[0])), [])

    def test_scan_noise_filter(self):
        scene = dict(objects=[dict(kind="block", name="b1", views=6, sticker=None, centre_m=[0, 0.2]),
                              dict(kind="block", name="b2", views=1, sticker=None, centre_m=[0.05, 0.2]),
                              dict(kind="block", name="b3", views=2, sticker="kitchen_1", centre_m=[0.1, 0.2]),
                              dict(kind="block", name="b4", views=None, centre_m=[0.15, 0.2])])
        self.assertEqual(SP.mark_noise(scene, 3), ["b2"])
        self.assertEqual([b["name"] for b in SP.blocks(scene)], ["b1", "b3", "b4"])


class SignalTest(unittest.TestCase):
    """/api/led and /api/beep on the console (PR #7): the simulator records, the real board writes I2C."""

    def test_led_and_beep(self):
        sys.path[:0] = [str(ROOT / "src" / p) for p in ("teleop", "adapters", "spatial")]
        try:
            import core
        except ImportError as exc:                 # numpy-free machines
            self.skipTest(str(exc))
        with tempfile.TemporaryDirectory() as d:
            c = core.Controller(d)
            self.assertEqual(c.set_led("blue")["rgb"], [0, 0, 255])
            self.assertEqual(c.set_led(None, [255, 200, 0])["colour"], "yellow")
            self.assertEqual(c.beep(50)["ms"], 50)
            self.assertEqual(c.status()["signal"]["led"]["colour"], "yellow")
            for bad in (("pink", None), (None, [1, 2]), (None, [300, 0, 0])):
                with self.assertRaises(ValueError):
                    c.set_led(*bad)
            with self.assertRaises(ValueError):
                c.beep(5000)


class GatewayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import serve as S
        cls.S = S
        cls.tmp = tempfile.TemporaryDirectory()
        d = Path(cls.tmp.name)
        cls.log = d / "log.jsonl"
        cls.log.write_text("", encoding="utf-8")
        cls.state = S.State(cls.log)
        cls.state.scripts = FS.Store(ROOT / "config" / "flows", d / "saved")
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), S.Handler)
        cls.server.state = cls.state
        cls.port = cls.server.server_address[1]
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.tmp.cleanup()

    def call(self, path, body=None):
        url = f"http://127.0.0.1:{self.port}{path}"
        req = urllib.request.Request(url, data=None if body is None else json.dumps(body).encode(),
                                     method="GET" if body is None else "POST",
                                     headers={"Content-Type": "application/json", "Origin": f"http://127.0.0.1:{self.port}"})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b"{}")

    def test_list_get_check(self):
        status, body = self.call("/api/scripts")
        self.assertEqual(status, 200)
        names = {s["name"]: s for s in body["scripts"]}
        self.assertTrue({"sort", "gesture_scan", "gesture_sort", "dance", "stack", "carry", "gripper_check", "ready_signal"} <= set(names))
        self.assertTrue(names["dance"]["runnable"] and names["gesture_sort"]["runnable"])
        self.assertFalse(names["ready_signal"]["runnable"])
        status, cat = self.call("/api/scripts/capabilities")
        self.assertIn("wait_gesture", cat["capabilities"])
        status, got = self.call("/api/scripts/gripper_check")
        self.assertEqual(got["check"]["uses"], ["gripper", "notify", "pose", "wait"])
        self.assertNotIn("path", got)
        self.assertEqual(self.call("/api/scripts/nope")[0], 404)
        status, c = self.call("/api/scripts/check", dict(text="steps:\n  - step: dance\n"))
        self.assertEqual((status, c["ok"], c["errors"][0]["path"]), (200, False, "steps[0]"))

    def test_save_writes_an_event_and_conflicts(self):
        text = "title: 测试\nsteps:\n  - step: home\n"
        status, got = self.call("/api/scripts/save", dict(name="t1", text=text))
        self.assertEqual(status, 200, got)
        events, _ = L.read(self.log)
        changed = [e for e in events if e["event"] == "script_changed"]
        self.assertEqual((changed[-1]["name"], changed[-1]["action"], changed[-1]["by"]), ("t1", "saved", "web"))
        self.assertEqual(L.validate(changed[-1]), [])
        self.call("/api/scripts/save", dict(name="t1", text=text + "  - step: home\n", rev=got["rev"]))
        status, body = self.call("/api/scripts/save", dict(name="t1", text=text, rev=got["rev"]))
        self.assertEqual(status, 409)
        self.assertIn("current", body)
        self.assertEqual(self.call("/api/scripts/save", dict(name="sort", text=text))[0], 400)
        self.assertEqual(self.call("/api/scripts/delete", dict(name="t1"))[0], 200)

    def test_run_preset_is_the_script(self):
        import serve as S
        from unittest.mock import patch
        with patch.object(S, "PRESETS", S.PRESETS + ("wave",)):   # a preset name with no script behind it
            status, body = self.call("/api/cmd", dict(cmd="run_preset", preset="wave"))
        self.assertEqual(status, 501)
        self.assertIn("流程脚本", body["error"])
        for preset in ("dance", "stack", "carry"):          # each is config/flows/<preset>.yaml; no service here
            status, body = self.call("/api/cmd", dict(cmd="run_preset", preset=preset))
            self.assertEqual(status, 409, preset)
            self.assertIn("未接硬件服务", body["error"])      # 流9：新流程的执行侧是 /api/v1，不是旧控制台

    def test_run_script_refuses_before_spawning(self):
        status, body = self.call("/api/cmd", dict(cmd="run_script", name="ready_signal"))
        self.assertEqual(status, 409)
        self.assertIn("还不可用", body["error"])
        status, body = self.call("/api/cmd", dict(cmd="run_script", name="gripper_check"))
        self.assertEqual(status, 409)                       # no hardware service in this test
        self.assertIn("未接硬件服务", body["error"])


if __name__ == "__main__":
    unittest.main()
