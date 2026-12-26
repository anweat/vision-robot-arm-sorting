"""The outward HTTP service (src/web/serve.py) the pages are built against. Standard library only.

It must answer the same four paths as the simulation backend (日志契约 §5), so a page written
here keeps working when the data source switches from simulation to the real machine. It also
carries the stage-1 acceptance numbers: page rows == log lines, and events rendered within 1 s.
"""
import json
import http.client
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'web'))
sys.path.insert(0, str(ROOT / 'src' / 'tools'))
import serve as S  # noqa: E402
import log_contract as L  # noqa: E402

SAMPLE = ROOT / 'samples' / 'log_sim_8rounds.jsonl'


class ServiceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.log = Path(cls.tmp.name) / 'log.jsonl'
        cls.log.write_text(SAMPLE.read_text(encoding='utf-8'), encoding='utf-8')
        cls.state = S.State(cls.log)
        cls.server = ThreadingHTTPServer(('127.0.0.1', 0), S.Handler)
        cls.server.state = cls.state
        cls.port = cls.server.server_address[1]
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.tmp.cleanup()

    def _get(self, path):
        with urllib.request.urlopen(f'http://127.0.0.1:{self.port}{path}', timeout=5) as r:
            return r.status, r.read(), r.headers

    def _get_json(self, path):
        status, body, _ = self._get(path)
        return status, json.loads(body)

    def _sse(self, path, want=4000):
        """SSE 是常连接，只读够 want 字节就断开，不能读到 EOF。"""
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5)
        try:
            conn.request('GET', path)
            response = conn.getresponse()
            ctype = response.getheader('Content-Type') or ''
            buf = b''
            while len(buf) < want:
                chunk = response.read1(want - len(buf))
                if not chunk:
                    break
                buf += chunk
            return response.status, ctype, buf.decode('utf-8')
        finally:
            conn.close()

    def _post(self, body):
        req = urllib.request.Request(f'http://127.0.0.1:{self.port}/api/cmd',
                                     data=json.dumps(body).encode(), method='POST',
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b'{}')

    # ---- the four log paths --------------------------------------------
    def test_log_pagination_matches_the_log_line_count(self):
        _, total = L.read(self.log)
        status, page = self._get_json('/api/log?after=0&limit=3')
        self.assertEqual(status, 200)
        self.assertEqual(page['contract_version'], L.VERSION)
        self.assertEqual([e['seq'] for e in page['events']], [1, 2, 3])
        self.assertEqual(page['total'], total)
        status, rest = self._get_json(f"/api/log?after={page['next']}&limit=2000")
        self.assertEqual(page['total'], len(page['events']) + len(rest['events']))

    def test_records_and_summary_agree_with_the_contract_implementation(self):
        events, _ = L.read(self.log)
        _, records = self._get_json('/api/log/records')
        _, summary = self._get_json('/api/log/summary')
        self.assertEqual(records['records'], L.records(events))
        self.assertEqual(summary, L.summary(events))

    def test_every_served_event_keeps_the_contract(self):
        _, page = self._get_json('/api/log?after=0&limit=2000')
        problems = [(e['seq'], p) for e in page['events'] for p in L.validate(e)]
        self.assertEqual(problems, [])

    def test_log_stream_pushes_numbered_sse_events(self):
        status, ctype, chunk = self._sse('/api/log/stream?after=0')
        self.assertEqual(status, 200)
        self.assertIn('text/event-stream', ctype)
        self.assertIn('id: 1\n', chunk)
        self.assertIn('"seq":1', chunk.replace(' ', ''))    # data 行是带 seq 的事件 JSON

    def test_stream_resumes_from_last_event_id(self):
        status, ctype, chunk = self._sse('/api/log/stream?after=3')
        self.assertEqual(status, 200)
        ids = [int(line[4:]) for line in chunk.splitlines() if line.startswith('id: ')]
        self.assertTrue(ids)
        self.assertNotIn(1, ids)
        self.assertEqual(min(ids), 4)

    # ---- status and cmd --------------------------------------------------
    def test_status_reports_mode_and_latest_readback(self):
        _, status = self._get_json('/api/status')
        self.assertEqual(status['mode'], self.state.mode)
        self.assertEqual(status['contract_version'], L.VERSION)

    def test_set_mode_is_accepted_and_written_to_the_log(self):
        before, _ = L.read(self.log)
        status, reply = self._post({'cmd': 'set_mode', 'mode': 'auto', 'source': 'web'})
        self.assertEqual(status, 200)
        self.assertEqual(reply['mode'], 'auto')
        self.assertEqual(self.state.status()['mode'], 'auto')
        events, _ = L.read(self.log)
        changed = [e for e in events if e['event'] == 'mode_changed']
        self.assertEqual(len(changed), 1)
        self.assertEqual(L.validate(changed[0]), [])        # 拟定事件也要守契约
        self.assertEqual(changed[0]['previous'], 'manual')
        self.assertEqual(len(events), len(before) + 1)

    def test_rejected_commands_do_not_touch_the_log(self):
        before, _ = L.read(self.log)
        for body, code in [({'cmd': 'set_mode', 'mode': 'nope'}, 400),
                           ({'cmd': 'nope'}, 400),
                           ({'cmd': 'set_mode'}, 400),
                           ({'cmd': 'set_joints', 'joints_deg': [90] * 6}, 501),
                           ({'cmd': 'move_to', 'target_cm': [0, 16, 2]}, 501),
                           ({'cmd': 'goto', 'pose': [90] * 6}, 501),
                           ({'cmd': 'gripper', 'action': 'grip'}, 501),
                           ({'cmd': 'enable'}, 501),
                           ({'cmd': 'takeover'}, 501),
                           ({'cmd': 'speed', 'speed': 20}, 501),
                           ({'cmd': 'drive', 'mode': 'joint', 'v': [0, 0, 0, 0]}, 501),
                           ({'cmd': 'led', 'colour': 'green'}, 501),
                           ({'cmd': 'beep', 'ms': 120}, 501),
                           ({'cmd': 'run_preset', 'preset': 'wiggle'}, 400)]:
            status, reply = self._post(body)
            self.assertEqual(status, code, body)
            self.assertIn('error', reply, body)
        after, _ = L.read(self.log)
        self.assertEqual(len(after), len(before))           # 没有写入半条事件

    def test_gesture_preview_and_camera_do_not_trigger_actions(self):
        self.assertEqual(self._post({'cmd': 'gesture_once'})[0], 501)
        device = Mock()
        device.frame.return_value = {'jpeg': b'camera'}
        device.detect.return_value = {'results': [{'label': 'ok', 'conf': 0.85}]}
        with patch.object(self.state, 'device', device), patch.object(self.state, 'interact') as interact, \
                patch.object(S.subprocess, 'Popen') as spawn:
            self.assertEqual(self._get('/api/frame')[1], b'camera')
            code, r = self._post({'cmd': 'gesture_once'})
            self.assertEqual(code, 200)
            self.assertEqual(r['prediction'], {'label': 'ok', 'confidence': 0.85})
            device.detect.assert_called_once_with('gesture', conf=0.0)
            device.detect.return_value = {'results': []}
            self.assertIsNone(self._post({'cmd': 'gesture_once'})[1]['prediction'])
            device.detect.side_effect = S.RemoteError('unavailable', 'no model')
            self.assertEqual(self._post({'cmd': 'gesture_once'})[0], 502)
            interact.assert_not_called()
            spawn.assert_not_called()

    def test_home_flow_buttons_and_busy_rejection(self):
        state = S.State(Path(self.tmp.name) / 'buttons.jsonl', hardware='http://127.0.0.1:1')
        with patch.object(self.server, 'state', state), patch.object(S.subprocess, 'Popen') as spawn, \
                patch.object(S, 'ROOT', Path(self.tmp.name)):
            self.assertTrue(self._get_json('/api/flow')[1]['process']['hardware_configured'])
            spawn.return_value.pid = 123
            spawn.return_value.poll.return_value = None
            for body, script in [({'cmd': 'start'}, 'sort'), ({'cmd': 'run_script', 'name': 'stack'}, 'stack'),
                                 ({'cmd': 'run_preset', 'preset': 'carry'}, 'carry')]:
                state.flow = None
                self.assertEqual(self._post(body)[0], 200)
                args = spawn.call_args.args[0]
                self.assertEqual(Path(args[args.index('--script') + 1]).name, script + '.yaml')
                self.assertEqual(args[args.index('--hardware') + 1], state.hardware)
                self.assertGreaterEqual(self._post(body)[0], 400)
            self.assertEqual(spawn.call_count, 3)

    def test_stop_is_accepted(self):
        status, reply = self._post({'cmd': 'stop', 'source': 'web'})
        self.assertEqual(status, 200)
        self.assertTrue(reply['ok'])

    # ---- pages and misc ---------------------------------------------------
    def test_pages_are_served_from_the_same_port(self):
        for path in ('/', '/style.css', '/js/app.js', '/js/contract.js', '/js/api.js'):
            status, body, headers = self._get(path)
            self.assertEqual(status, 200, path)
        status, _, _ = self._get('/js/app.js')
        self.assertEqual(status, 200)

    def test_unknown_paths_are_404_not_crashes(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._get('/api/nope')
        self.assertEqual(ctx.exception.code, 404)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._get('/js/../../serve.py')
        self.assertEqual(ctx.exception.code, 404)

    def test_replayer_writes_the_sample_at_wall_clock_time(self):
        state = S.State(Path(self.tmp.name) / 'replay.jsonl')
        replayer = S.Replayer(SAMPLE, state, speed=50)
        replayer.start()
        replayer.join(timeout=30)
        events, total = L.read(state.log_path)
        self.assertEqual(len(events), total)
        self.assertGreater(len(events), 100)
        for e in events:
            self.assertLessEqual(e['t'], time.time() + 1)   # t 已改成写入时刻
        self.assertEqual(L.validate([e for e in events if e['event'] in L.EVENTS][0]), [])

    # ---- 写操作的边界：同源 + JSON，不放开跨源 -------------------------------
    def _post_raw(self, body: bytes, headers: dict):
        req = urllib.request.Request(f'http://127.0.0.1:{self.port}/api/cmd',
                                     data=body, method='POST', headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b'{}')

    def test_cross_origin_write_is_rejected(self):
        status, reply = self._post_raw(
            json.dumps({'cmd': 'stop'}).encode(),
            {'Content-Type': 'application/json', 'Origin': 'http://evil.example'})
        self.assertEqual(status, 403)
        self.assertIn('error', reply)

    def test_same_origin_write_is_accepted(self):
        status, reply = self._post_raw(
            json.dumps({'cmd': 'stop'}).encode(),
            {'Content-Type': 'application/json',
             'Origin': f'http://127.0.0.1:{self.port}', 'Host': f'127.0.0.1:{self.port}'})
        self.assertEqual(status, 200)
        self.assertTrue(reply['ok'])

    def test_non_json_write_is_rejected(self):
        # 表单/纯文本可以绕过 CORS 预检直接打过来，必须按 Content-Type 挡掉
        status, _ = self._post_raw(b'cmd=stop', {'Content-Type': 'text/plain'})
        self.assertEqual(status, 415)

    def test_no_cors_wildcard_on_answers(self):
        _, _, headers = self._get('/api/status')
        self.assertNotIn('Access-Control-Allow-Origin', headers)


class TokenTest(unittest.TestCase):
    """--token 打开后：静态页面照常能开（不然白屏），API 才校验口令。"""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.state = S.State(Path(cls.tmp.name) / 'log.jsonl', token='s3cret')
        cls.server = ThreadingHTTPServer(('127.0.0.1', 0), S.Handler)
        cls.server.state = cls.state
        cls.port = cls.server.server_address[1]
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.tmp.cleanup()

    def _status(self, path):
        try:
            with urllib.request.urlopen(f'http://127.0.0.1:{self.port}{path}', timeout=5) as r:
                return r.status
        except urllib.error.HTTPError as e:
            return e.code

    def test_static_pages_load_without_a_token(self):
        for path in ('/', '/style.css', '/js/app.js'):
            self.assertEqual(self._status(path), 200, path)

    def test_api_needs_the_token(self):
        self.assertEqual(self._status('/api/status'), 401)
        self.assertEqual(self._status('/api/status?token=wrong'), 401)
        self.assertEqual(self._status('/api/status?token=s3cret'), 200)


class _FakeConsole(BaseHTTPRequestHandler):
    """最小假控制台：GET /api/bootstrap 给凭证、GET /api/status 给 revision，
    其余 POST 按 cfg['move_queue'] 排队返回（测 Console.move 的 409 分类与重试）。"""

    def log_message(self, *a):
        pass

    def _send(self, obj, status=200):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        cfg = self.server.cfg
        if self.path == "/api/bootstrap":
            return self._send({"token": "t"})
        if self.path == "/api/status":
            cfg["status_calls"] += 1
            return self._send({"revision": cfg["revision"]})
        self._send({}, 404)

    def do_POST(self):
        cfg = self.server.cfg
        n = int(self.headers.get("Content-Length", 0) or 0)
        if n:
            self.rfile.read(n)
        cfg["move_calls"] += 1
        if cfg["move_queue"]:
            status, payload = cfg["move_queue"].pop(0)
            return self._send(payload, status)
        self._send({"ok": True})


class ConsoleMoveTest(unittest.TestCase):
    """控制台的 409 一律原样上抛，不改写真因（画面过期、另一端持有操作权、正在运动）。"""

    def setUp(self):
        self.cfg = {"revision": 18, "status_calls": 0, "move_calls": 0, "move_queue": []}
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), _FakeConsole)
        self.server.cfg = self.cfg
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.console = S.Console(f"http://127.0.0.1:{self.port}")

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def test_non_revision_409_is_raised_verbatim_without_retry(self):
        msg = "未使能、连接超时或正在运动；指令不排队"
        self.cfg["move_queue"] = [(409, {"error": msg})]
        with self.assertRaises(S.ConsoleError) as cm:
            self.console.move("/api/move", {"joints": [90, 90, 90, 90, 90, 90]})
        self.assertEqual(str(cm.exception), msg)          # 真因不被改写
        self.assertIsNone(cm.exception.reason)            # 不带 reason → 不当 revision 冲突
        self.assertEqual(cm.exception.status, 409)
        self.assertEqual(self.cfg["move_calls"], 1)       # 没有重试

    def test_no_revision_retry_any_more(self):
        """文档 32：控制台不再要求 revision，网关也不再重读重试；连 revision_conflict 也原样上抛。"""
        self.cfg["move_queue"] = [
            (409, {"error": "状态已变化，请刷新后重新点动", "reason": "revision_conflict"}),
            (200, {"ok": True}),
        ]
        with self.assertRaises(S.ConsoleError) as cm:
            self.console.move("/api/move", {"joints": [90, 90, 90, 90, 90, 90]})
        self.assertEqual(cm.exception.reason, "revision_conflict")
        self.assertEqual(self.cfg["move_calls"], 1)
        self.assertEqual(self.cfg["status_calls"], 0)      # 不再为了 revision 先读状态


class HardwareGripperTest(unittest.TestCase):
    """评审 2026-12-17: in flow mode there is no old console, so a voice/gesture gripper command goes to /api/v1."""

    def test_voice_gripper_goes_to_the_hardware_service(self):
        from unittest import mock
        done = []

        class FakeArm:
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                done.append("release")

            def gripper(self, action):
                done.append(action)

        class FakeClient:
            def __init__(self, url):
                done.append(url)

            def control(self, owner):
                done.append(owner)
                return FakeArm()

        gw = S.State.__new__(S.State)              # no __init__: only what run_command touches
        gw.console, gw.hardware, gw.flow = None, "http://127.0.0.1:8770", None
        gw.motion_lock = threading.Lock()
        with mock.patch("hardware.client.Client", FakeClient):
            said = gw.run_command("gripper", "grip")
        self.assertEqual(said, "夹爪 grip")
        self.assertEqual(done, ["http://127.0.0.1:8770", "web-gripper", "grip", "release"])


class SplitCommandTest(unittest.TestCase):
    def test_windows_paths_keep_their_backslashes(self):
        got = S.split_command(r'C:\Users\anwea\anaconda3\python.exe -m uv run --with "opencv-python<5" python', windows=True)
        self.assertEqual(got, [r'C:\Users\anwea\anaconda3\python.exe', '-m', 'uv', 'run', '--with', 'opencv-python<5', 'python'])
        self.assertEqual(S.split_command("--bins 'bins_acrylic_v2_pair'", windows=False), ['--bins', 'bins_acrylic_v2_pair'])


class ConsoleKindTest(unittest.TestCase):
    """仿真还是实机：看控制台回读自报的 mode，一次失败的探测不能把仿真永久当成实机（2026-11-20 Windows 上作业台画成骨架）。"""

    def test_mode_decides(self):
        with tempfile.TemporaryDirectory() as d:
            st = S.State(Path(d) / 'log.jsonl')
            self.assertFalse(st.console_sim())                     # 没接控制台
            st.console = object()
            self.assertFalse(st.console_sim())                     # 还没有回读
            st.console_status = {'mode': 'hardware'}
            self.assertFalse(st.console_sim())
            st.console_status = {'mode': 'simulation'}
            self.assertTrue(st.console_sim())


class PerceptionEndpointTest(unittest.TestCase):
    """语音 / 手势端点：text / label 直通联调整条链路，模型未部署时 501 不假装识别，
    识别输入写 interaction 事件且守日志契约。"""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.log = Path(cls.tmp.name) / 'log.jsonl'
        cls.log.write_text(SAMPLE.read_text(encoding='utf-8'), encoding='utf-8')
        # 不挂控制台、不配模型目录：测直通与降级，不碰真推理
        cls.state = S.State(cls.log)
        cls.server = ThreadingHTTPServer(('127.0.0.1', 0), S.Handler)
        cls.server.state = cls.state
        cls.port = cls.server.server_address[1]
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.tmp.cleanup()

    def _post(self, path, body):
        req = urllib.request.Request(f'http://127.0.0.1:{self.port}{path}',
                                     data=json.dumps(body).encode(), method='POST',
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read() or b'{}')

    def _new_events(self, before_count):
        events, _ = L.read(self.log)
        return events[before_count:]

    # ---- 语音/手势：判定在网关（intents），受理的指令由网关执行并写 interaction ----------------
    def test_interact_state_is_local(self):
        with urllib.request.urlopen(f'http://127.0.0.1:{self.port}/api/interact', timeout=5) as r:
            state = json.loads(r.read())
        self.assertIn('armed', state)
        self.assertIn('listen', state)
        self.assertEqual(state['gesture']['labels'], ['fist', 'like', 'ok', 'palm'])

    def test_unarmed_gesture_is_recorded_not_run(self):
        self._post('/api/interact/arm', {'armed': False})
        before, _ = L.read(self.log)
        for _ in range(3):
            status, reply = self._post('/api/interact/gesture', {'label': 'ok', 'confidence': 0.95})
        self.assertEqual((status, reply['status']), (200, 'rejected'))
        self.assertIn('未武装', reply['reason'])
        with urllib.request.urlopen(f'http://127.0.0.1:{self.port}/api/interact', timeout=5) as r:
            recent = json.loads(r.read())['recent']
        self.assertEqual((recent[-1]['source'], recent[-1]['input']), ('gesture', 'ok'))   # 流程脚本的「等手势」读这里
        self.assertEqual([e for e in self._new_events(len(before)) if e.get('event') == 'interaction'], [])

    def test_stop_is_always_allowed_and_logged_once(self):
        self._post('/api/interact/arm', {'armed': False})
        before, _ = L.read(self.log)
        status, reply = self._post('/api/interact/voice', {'text': '请停止'})
        self.assertEqual((status, reply['status'], reply['command']), (200, 'accepted', 'stop'))
        new = self._new_events(len(before))
        self.assertEqual([e['event'] for e in new], ['stopped', 'interaction'])
        self.assertEqual(L.validate(new[-1]), [])

    def test_armed_start_without_console_is_rejected_with_reason(self):
        self._post('/api/interact/arm', {'armed': True})
        try:
            status, reply = self._post('/api/interact/voice', {'text': '开始'})
        finally:
            self._post('/api/interact/arm', {'armed': False})
        self.assertEqual((status, reply['status']), (200, 'rejected'))
        # 归3 之后「开始」只走硬件服务：没有硬件服务就拒绝（旧控制台不再是执行侧）
        self.assertIn('硬件服务', reply['reason'])

    def test_bad_input_is_409(self):
        self.assertEqual(self._post('/api/interact/gesture', {'label': 'wave', 'confidence': 0.9})[0], 409)
        self.assertEqual(self._post('/api/interact/voice', {'text': 5})[0], 409)

    def test_old_voice_and_gesture_paths_are_gone(self):
        # 旧的 /api/voice、/api/gesture 已下线：两套识别口径不能并存
        self.assertEqual(self._post('/api/voice', {'text': '启动'})[0], 404)
        self.assertEqual(self._post('/api/gesture', {'label': 'fist'})[0], 404)

    def test_unknown_paths_still_404(self):
        status, _ = self._post('/api/voice2', {})
        self.assertEqual(status, 404)


class StopReachesTheHardwareServiceTest(unittest.TestCase):
    """停止必须直接发 motion/stop：只杀流程进程，手臂要等操作权过期（约 2 s）才停。"""

    def setUp(self):
        self.seen = seen = []

        class H(BaseHTTPRequestHandler):
            def do_POST(self):
                self.rfile.read(int(self.headers.get('Content-Length') or 0))
                seen.append((self.path, self.headers.get('X-Arm-Client')))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'{}')

            def log_message(self, *a):
                pass
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), H)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log = Path(tmp.name) / 'log.jsonl'
        self.url = f'http://127.0.0.1:{self.server.server_port}'

    def test_stop_posts_motion_stop(self):
        self.assertIsNone(S.State(self.log, hardware=self.url).stop_all('web'))
        self.assertEqual(self.seen, [('/api/v1/motion/stop', '1')])

    def test_it_is_sent_again_once_the_flow_process_is_gone(self):
        state = S.State(self.log, hardware=self.url)
        state.flow = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])
        self.addCleanup(lambda: state.flow.poll() is None and state.flow.kill())
        self.assertIsNone(state.stop_all('web'))
        self.assertIsNotNone(state.flow.poll())
        self.assertEqual(len(self.seen), 2)

    def test_a_service_that_does_not_answer_is_not_reported_as_stopped(self):
        state = S.State(self.log, hardware='http://127.0.0.1:9')
        with self.assertRaisesRegex(ValueError, '硬件停止未确认'):
            state.stop_all('web')
        with self.assertRaises(ValueError):
            state.run_command('stop', None)


class FlowEndpointTest(unittest.TestCase):
    """文档 32：任务页与报警红条用的 /api/flow、alarm_ack、release；不接控制台也要答得上来。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.log = Path(self.tmp.name) / 'log.jsonl'
        sess = ROOT / 'data' / 'flow' / f'_test_{time.time_ns()}'
        (sess / 'scan_01').mkdir(parents=True)
        self.addCleanup(lambda: __import__('shutil').rmtree(sess, ignore_errors=True))
        (sess / 'scan_01' / 'located.json').write_text(json.dumps(dict(objects=[
            dict(name='b1', kind='block', centre_m=[0.0, 0.2], **{'class': 'kitchen'}),
            dict(name='b2', kind='block', centre_m=[0.095, 0.14], **{'class': 'kitchen'}),
            dict(name='bin2', kind='bin', centre_m=[0.095, 0.14], yaw_deg=0, size_m=[0.084, 0.084, 0.042],
                 **{'class': 'kitchen'})])), encoding='utf-8')
        lines = [dict(t=1.0, event='step', session=sess.name, step='scan', state='done'),
                 dict(t=2.0, event='alarm', kind='grip_failed', summary='空爪', block='b1', needs_ack=True),
                 dict(t=3.0, event='alarm', kind='jammed', summary='卡住', needs_ack=True),
                 dict(t=4.0, event='alarm_ack', kind='jammed', by='web')]
        self.log.write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in lines), encoding='utf-8')
        self.state = S.State(self.log)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), S.Handler)
        self.server.state = self.state
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def call(self, path, body=None):
        req = urllib.request.Request(f'http://127.0.0.1:{self.port}{path}',
                                     data=json.dumps(body).encode() if body is not None else None,
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def test_flow_summary_lists_table_blocks_bins_and_open_alarms(self):
        status, flow = self.call('/api/flow')
        self.assertEqual(status, 200)
        self.assertEqual(flow['scan'], 'scan_01')
        self.assertEqual([(b['name'], b['in_bin']) for b in flow['blocks']], [('b1', None), ('b2', 'bin2')])
        self.assertEqual([a['kind'] for a in flow['alarms']], ['grip_failed'])     # jammed was acknowledged
        self.assertFalse(flow['process']['running'])

    def test_ack_all_and_events_keep_the_contract(self):
        self.assertEqual(self.call('/api/cmd', {'cmd': 'alarm_ack', 'kind': '*'})[0], 200)
        self.assertEqual(self.call('/api/flow')[1]['alarms'], [])
        events, _ = L.read(self.log)
        self.assertTrue(all(not L.validate(e) for e in events))

    def test_voice_cannot_start_while_an_alarm_is_open_and_release_does_not_stop(self):
        reply = self.state.start_task(source='voice')
        self.assertFalse(reply['ok'])
        self.assertIn('报警', reply['error'])
        status, body = self.call('/api/cmd', {'cmd': 'release'})
        self.assertEqual((status, body['ok']), (200, True))
        self.assertFalse(any(e['event'] == 'stopped' for e in L.read(self.log)[0]))


class StartTaskChoiceTest(unittest.TestCase):
    """「开始」只跑分步编排器：旧流水线已归档（doc 55 归3），--task pipeline 不再存在。"""

    class _Console:
        base = 'http://127.0.0.1:8770'

        def stop(self):
            return None

    class _Proc:
        pid = 4242

        def poll(self):
            return None

    def started(self, hardware='http://127.0.0.1:8771'):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        state = S.State(Path(tmp.name) / 'log.jsonl', console=self._Console(), hardware=hardware)
        state.flow_out = None
        seen = {}

        def popen(cmd, **kw):
            seen['cmd'] = cmd
            kw['stdout'].close()
            return self._Proc()
        real = S.subprocess.Popen
        S.subprocess.Popen = popen
        try:
            reply = state.start_task(source='web')
        finally:
            S.subprocess.Popen = real
        return reply, seen['cmd']

    def test_the_start_runs_the_step_flow(self):
        reply, cmd = self.started()
        self.assertTrue(reply['ok'])
        self.assertEqual(reply['task'], 'flow')
        self.assertEqual(Path(cmd[1]), ROOT / 'src' / 'flow' / 'orchestrator.py')
        self.assertIn('--really', cmd)
        self.assertEqual(cmd[cmd.index('--script') + 1], 'config/flows/sort.yaml')
        # 流9：新流程走 /api/v1，不再把旧控制台的地址交给编排器
        self.assertEqual(cmd[cmd.index('--hardware') + 1], 'http://127.0.0.1:8771')
        self.assertNotIn('--console', cmd)

    def test_the_step_flow_is_refused_without_a_hardware_service(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        state = S.State(Path(tmp.name) / 'log.jsonl', console=self._Console())
        reply = state._spawn_flow(['--script', 'config/flows/sort.yaml'], 'web', 'start')
        self.assertFalse(reply['ok'])
        self.assertIn('硬件服务', reply['error'])
        self.assertIsNone(state.flow)


class _FakeHardware:
    """In-memory subset of the /api/v1 motion protocol for adapter tests (no network)."""

    url = "http://hardware.invalid"

    def __init__(self):
        self.pose = [90, 105, 5, 5, 92, 30]
        self.command = list(self.pose)
        self.lease = None
        self.grip = None
        self.runs = []
        self.dry_runs = []
        self.calls = []
        self.stop_calls = 0
        self.signals = []
        self.fail_on = None
        self.fail_error = None

    def state(self):
        return dict(t=1.0, readback_deg=list(self.pose), observed_at=1.0,
                    command_deg=list(self.command), moving=False, run=None,
                    lease=self.lease, grip=self.grip, error=None)

    def _resolve(self, waypoint):
        way = list(waypoint) + [None] * (6 - len(waypoint))
        return [old if value is None else int(round(value)) for old, value in zip(self.command, way)]

    def _checked_targets(self, body):
        targets = [self._resolve(w) for w in body["waypoints_deg"]]
        for target in targets:
            if not 60 <= target[4] <= 175:
                raise S.RemoteError("limit", f"servo 5: target {target[4]} outside [60, 175]")
        return targets

    def json(self, path, body=None, timeout=40):
        self.calls.append((path, body))
        if self.fail_on == path:
            raise self.fail_error
        if path == "motion/state":
            return self.state()
        if path == "motion/lease":
            action, owner = body["action"], body["owner"]
            if action == "claim":
                if self.lease not in (None, owner):
                    raise S.RemoteError("lease_held", f"{self.lease} 正在控制")
                self.lease = owner
            elif action == "beat":
                if self.lease != owner:
                    raise S.RemoteError("lease_lost", "没有操作权或已过期")
            elif action == "takeover":
                self.lease = owner
            elif action == "release":
                if self.lease == owner:
                    self.lease = None
            else:
                raise S.RemoteError("bad_request", "action 只允许 claim / beat / release / takeover")
            return self.state()
        if path == "motion/stop":
            self.stop_calls += 1
            self.lease = None
            return self.state()
        if path == "motion/signal":
            self.signals.append(dict(body))
            reply = {}
            if body.get("led") is not None:
                reply["led"] = dict(colour=body["led"], rgb=[0, 255, 0], at=1.0)
            if body.get("beep_ms") is not None:
                reply["beep"] = dict(ms=int(body["beep_ms"]), at=1.0)
            return reply
        if path == "motion/run":
            if body.get("dry"):
                self.dry_runs.append(dict(body))
                return dict(dry=True, poses_deg=self._checked_targets(body), segments=1, seconds=0.4)
            if self.lease != body.get("owner"):
                raise S.RemoteError("lease_lost", "没有操作权或已过期")
            if "gripper" in body:
                action = body["gripper"]
                command, readback = {"open": (100, 100), "wide": (90, 90), "grip": (133, 125)}[action]
                result = "holding" if action == "grip" else None
                self.grip = dict(action=action, command=command, readback=readback,
                                 holding=action == "grip", result=result)
                self.command[5], self.pose[5] = command, readback
                self.runs.append(dict(body))
                return dict(id="m-1", state="done", reached_deg=[list(self.pose)], grip=result, error=None, timing={})
            targets = self._checked_targets(body)
            self.runs.append(dict(body))
            for target in targets:
                self.command, self.pose = list(target), list(target)
            return dict(id="m-1", state="done", reached_deg=[list(self.pose)], grip=None, error=None, timing={})
        raise AssertionError(path)


class HardwareManualConsoleTest(unittest.TestCase):
    """--hardware alone (no --console) now serves the old manual commands over /api/v1."""

    def setUp(self):
        self.client = _FakeHardware()
        self.console = S.HardwareConsole(self.client)
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.log = Path(self.tmp.name) / 'log.jsonl'

    def test_state_mapping_gives_the_page_pose_readback_and_fk(self):
        status = self.console.status()
        self.assertEqual(status["mode"], "hardware")
        self.assertEqual(status["pose"], [90, 105, 5, 5, 92, 30])
        self.assertEqual(status["command"], [90, 105, 5, 5, 92, 30])
        self.assertFalse(status["armed"])
        self.assertEqual(status["speed"]["value"], 20.0)
        self.assertEqual(status["speed"]["step_deg"], 8.0)
        self.assertEqual(status["limits"]["5"], [60.0, 175.0])
        self.assertIsNotNone(status["fk"]["tip"])
        state = S.State(self.log, console=self.console)
        state.console_status = status
        arm = state.arm()
        self.assertTrue(arm["attached"])
        self.assertEqual(arm["joints_deg"], status["pose"])
        self.assertEqual(arm["tip_cm"], [round(v * 100, 2) for v in status["fk"]["tip"]])
        self.assertEqual(arm["speed"]["value"], 20.0)
        self.assertEqual(arm["limits"]["5"], [60.0, 175.0])
        self.assertIsNone(arm["grip_action"])
        self.assertIs(state.console, self.console)         # an explicit --console is never replaced

    def test_goto_validates_pose_and_named_pose_then_leases_and_runs(self):
        plan = self.console.goto(pose=[90, 100, 10, 10, 91], dry=True)
        self.assertEqual(plan["segment_count"], 1)
        self.assertEqual(len(plan["segments"]), 1)
        self.assertIsNone(self.client.lease)              # dry planning needs no lease
        self.assertEqual(self.client.runs, [])
        for bad in ([90, 100], [90, 100, 10, 10, 91, "x"], "pose", [True, 100, 10, 10, 91, 30]):
            with self.assertRaises(ValueError):
                self.console.goto(pose=bad, dry=True)
        with self.assertRaises(ValueError):
            self.console.goto(named="no_such_pose", dry=True)
        with self.assertRaises(S.HardwareConsoleError) as cm:
            self.console.goto(pose=[90, 100, 10, 10, 180], dry=True)
        self.assertEqual(cm.exception.code, "limit")
        self.assertEqual(self.client.runs, [])
        self.console.goto(named="upright")
        self.assertEqual(self.client.lease, "web")
        run = self.client.runs[-1]
        self.assertEqual(run["owner"], "web")
        self.assertEqual(run["waypoints_deg"], [[90, 90, 90, 90, None, None]])
        self.assertEqual(run["speed_deg_s"], 20.0)
        self.assertTrue(any(path == "motion/lease" and body["action"] == "claim"
                            for path, body in self.client.calls))

    def test_set_joints_plans_then_runs_one_absolute_pose(self):
        self.assertEqual(self.console.set_joints([90, 100, 10, 10, 92, 30], [90, 105, 5, 5, 92, 30]), 1)
        self.assertEqual(self.client.runs[0]["waypoints_deg"], [[90, 100, 10, 10, 92, 30]])
        self.assertEqual(len(self.client.dry_runs), 1)
        with self.assertRaises(ValueError):
            self.console.set_joints([90, 100], [90, 105, 5, 5, 92, 30])
        with self.assertRaises(ValueError):
            self.console.set_joints([90, 100, 10, 10, 92, 30], [None] * 6)
        before = len(self.client.runs)
        self.assertEqual(self.console.set_joints([90, 100, 10, 10, 92, 30], [90, 100, 10, 10, 92, 30]), 0)
        self.assertEqual(len(self.client.runs), before)

    def test_gripper_speed_signal_and_status_go_through_motion_endpoints(self):
        reply = self.console.gripper("grip")
        self.assertEqual(self.client.runs[-1]["gripper"], "grip")
        self.assertEqual(reply["grip"]["action"], "grip")
        self.assertTrue(reply["grip"]["holding"])
        with self.assertRaises(ValueError):
            self.console.gripper("squeeze")
        self.assertEqual(self.console.speed(25)["speed"]["value"], 25.0)
        self.console.goto(pose=[90, 100, 10, 10, 92, 30])
        self.assertEqual(self.client.runs[-1]["speed_deg_s"], 25.0)
        with self.assertRaises(ValueError):
            self.console.speed(2)
        with self.assertRaises(ValueError):
            self.console.speed("fast")
        led = self.console.request("/api/led", dict(colour="green"))
        self.assertEqual(led["led"]["colour"], "green")
        self.assertEqual(self.client.signals[-1], dict(led="green", beep_ms=None))
        beep = self.console.request("/api/beep", dict(ms=120))
        self.assertEqual(beep["beep"]["ms"], 120)
        self.assertEqual(self.client.signals[-1], dict(led=None, beep_ms=120))
        state = S.State(self.log, console=self.console)
        state.console_status = self.console.status()
        arm = state.arm()
        self.assertEqual(arm["signal"]["led"]["colour"], "green")
        self.assertEqual(arm["signal"]["beep"]["ms"], 120)
        self.assertEqual(arm["grip_action"], "grip")
        self.assertTrue(arm["holding"])

    def test_move_to_turns_cartesian_steps_into_checked_waypoint_runs(self):
        status = self.console.status()
        tip = status["fk"]["tip"]
        target = [round(tip[0] * 100 + 1.0, 2), round(tip[1] * 100, 2), round(tip[2] * 100, 2)]
        self.assertGreaterEqual(self.console.move_to(target, status), 1)
        self.assertTrue(self.client.runs)
        for run in self.client.runs:
            waypoint = run["waypoints_deg"][0]
            self.assertEqual(len(waypoint), 6)             # J5/J6 stay with the hardware base (grip is kept)
            self.assertIsNone(waypoint[4])
            self.assertIsNone(waypoint[5])
            self.assertEqual(run["speed_deg_s"], 20.0)
        self.assertEqual(self.client.lease, "web")
        with self.assertRaises(ValueError):
            self.console.move_to([0, "x", 2], status)
        with self.assertRaises(ValueError):
            self.console.move_to([999, 999, 999], status)  # more than MAX_MOVES: refused before any step

    def test_steps_end_for_every_distance_and_land_within_the_deadband(self):
        for chunks, steps in ((S.HardwareConsole._chunks, S.HardwareConsole.CARTESIAN_STEPS),
                              (S.Console._chunks, S.Console.CARTESIAN_STEPS)):
            for n in range(-600, 601):                         # 0.25 and 0.75 cm used to alternate +-0.5 for ever
                moves = chunks(n / 100, steps, .25)
                self.assertLessEqual(len(moves), 5)
                self.assertLessEqual(abs(n / 100 - sum(moves)), .25 + 1e-9, n)

    def test_a_stop_between_two_steps_ends_the_move(self):
        status = self.console.status()
        tip = [v * 100 for v in status["fk"]["tip"]]
        run = self.console._run

        def stop_after_the_first(body, timeout_s=None):
            out = run(body, timeout_s)
            self.console.stop()
            return out
        self.console._run = stop_after_the_first
        with self.assertRaises(S.HardwareMotionError) as cm:
            self.console.move_to([tip[0] + 1.5, tip[1], tip[2]], status)
        self.assertIn("已按停止", str(cm.exception))
        self.assertEqual((len(self.client.runs), cm.exception.steps_done), (1, 1))
        self.assertIsNone(self.client.lease)                   # the stop's release was not undone

    def test_a_stop_during_planning_keeps_the_move_from_starting(self):
        self.console.begin()
        self.console.goto(pose=[90, 100, 10, 10, 92, 30], dry=True)
        self.console.stop()
        with self.assertRaisesRegex(S.HardwareConsoleError, "已按停止"):
            self.console.goto(pose=[90, 100, 10, 10, 92, 30])
        self.assertEqual(self.client.runs, [])
        self.console.goto(pose=[90, 100, 10, 10, 92, 30])      # the next command is a new one
        self.assertEqual(len(self.client.runs), 1)

    def test_the_lease_is_taken_before_it_is_renewed(self):
        state = S.State(self.log, console=self.console)
        order = []
        state.arm_on = lambda: order.append(self.client.lease)
        S.Handler._begin(type("H", (), dict(state=state))(), self.console)
        self.assertEqual(order, ["web"])

    def test_stop_all_sends_motion_stop_and_reports_an_unconfirmed_stop(self):
        state = S.State(self.log, console=self.console)
        state.stop_all("web")
        self.assertEqual(self.client.stop_calls, 1)
        self.assertIsNone(self.client.lease)
        self.assertTrue(any(e.get("event") == "stopped" for e in L.read(self.log)[0]))
        self.client.fail_on = "motion/stop"
        self.client.fail_error = S.RemoteError("offline", "连不上硬件服务")
        with self.assertRaises(ValueError) as cm:
            state.stop_all("web")
        self.assertIn("硬件停止未确认", str(cm.exception))
        self.assertIn("offline", str(cm.exception))
        self.assertEqual(self.client.stop_calls, 1)

    def test_drive_rejects_bad_sticks_and_zero_does_not_move(self):
        for args in (("sideways", [0, 0, 0, 0], 0), ("joint", [2, 0, 0, 0], 0), ("joint", [0, 0, 0], 0)):
            with self.assertRaises(ValueError):
                self.console.drive(*args)
        reply = self.console.drive("joint", [0, 0, 0, 0], 0)
        self.assertFalse(reply["drive"]["active"])
        self.assertEqual(self.client.runs, [])

    def test_hardware_only_state_creates_the_adapter_and_http_uses_it(self):
        with patch.object(S, "Client", return_value=self.client):
            state = S.State(self.log, hardware="http://hardware.invalid")
        self.assertIsInstance(state.console, S.HardwareConsole)
        server = ThreadingHTTPServer(("127.0.0.1", 0), S.Handler)
        server.state = state
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def post(body):
            req = urllib.request.Request(f"http://127.0.0.1:{port}/api/cmd",
                                         data=json.dumps(body).encode(), method="POST",
                                         headers={"Content-Type": "application/json"})
            try:
                with urllib.request.urlopen(req, timeout=5) as r:
                    return r.status, json.loads(r.read())
            except urllib.error.HTTPError as e:
                return e.code, json.loads(e.read() or b"{}")

        code, reply = post(dict(cmd="gripper", action="grip"))
        self.assertEqual(code, 200, reply)
        self.assertTrue(reply["holding"])
        self.assertEqual(self.client.runs[-1]["gripper"], "grip")
        code, reply = post(dict(cmd="goto", named="upright"))
        self.assertEqual((code, reply.get("executed")), (200, True), reply)
        code, reply = post(dict(cmd="stop"))
        self.assertEqual(code, 200, reply)
        self.client.fail_on = "motion/stop"
        self.client.fail_error = S.RemoteError("offline", "gone")
        code, reply = post(dict(cmd="stop"))
        self.assertEqual(code, 502, reply)
        self.assertIn("硬件停止未确认", reply["error"])
        self.client.fail_on = "motion/state"
        self.client.fail_error = S.RemoteError("offline", "down")
        code, reply = post(dict(cmd="goto", named="upright"))
        self.assertEqual(code, 502, reply)
        self.assertIn("offline", reply["error"])
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/status", timeout=5) as r:
            status = json.loads(r.read())
        self.assertTrue(status["arm"]["attached"])
        self.assertIsNotNone(status["arm"]["joints_deg"])
        self.assertIsNone(status["joints_deg"])           # one source: the arm readback while attached


if __name__ == '__main__':
    unittest.main()
