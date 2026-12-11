"""flow/execute.py: a plan goes out through the hardware service (docs/current/55 流3).

No arm and no network: `DryRun` checks what a plan would send, and `FakeService` stands in for the hardware
service's `motion/run` (same request_id never runs twice, a stall leaves the readback where it stopped).
"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import execute as EX                  # noqa: E402
from flow import stages as ST                  # noqa: E402
from flow.session import FlowSession           # noqa: E402
from hardware.client import Arm, RemoteError   # noqa: E402

LOCATED = dict(objects=[
    dict(id=1, name="b1", kind="block", **{"class": "kitchen"}, centre_m=[0.0, 0.20], yaw_deg=5.0, size_m=[0.03] * 3,
         sigma_xy_m=0.005),
    dict(id=2, name="b2", kind="block", **{"class": "other"}, centre_m=[0.07, 0.24], yaw_deg=0.0, size_m=[0.03] * 3,
         sigma_xy_m=0.005),
    dict(id=3, name="bin2", kind="bin", **{"class": "kitchen"}, design="bins_acrylic_v2_pair", centre_m=[0.095, 0.14],
         yaw_deg=0.0, size_m=[0.084, 0.084, 0.042], sigma_xy_m=0.01),
])


class Spike(EX.DryRun):
    """A dry run that also records every target as it goes out, in the plan's own terms: the 5 joint angles of a
    move, the J6 of a gripper action or of a J6-only waypoint."""

    def __init__(self, start6):
        super().__init__(start6)
        self.targets, self.calls = [], []

    def _at(self, target6, base):
        self.targets.append(("move", tuple(int(round(base[j] if v is None else v)) for j, v in enumerate(target6[:5])))
                            if any(v is not None for v in target6[:5]) else ("j6", int(round(target6[5]))))

    def move(self, cmd5, speed_deg_s=None, settle=None):
        self.calls.append(dict(kind="move", speed=speed_deg_s, settle=settle))
        self._at(list(cmd5) + [None], self.pose)
        return super().move(cmd5, speed_deg_s=speed_deg_s, settle=settle)

    def gripper(self, action, j6, preclose_j6=None, speed_deg_s=None):
        self.calls.append(dict(kind="gripper", action=action, speed=speed_deg_s))
        self._at([None] * 5 + [j6], self.pose)
        return super().gripper(action, j6, preclose_j6=preclose_j6, speed_deg_s=speed_deg_s)

    def trajectory(self, waypoints, stops=(), speed_deg_s=None, settle=None):
        self.calls.append(dict(kind="trajectory", speed=speed_deg_s, settle=settle, waypoints=len(waypoints)))
        base = list(self.pose)
        rec = super().trajectory(waypoints, stops, speed_deg_s=speed_deg_s, settle=settle)
        prev = base
        for k, w in enumerate(waypoints):
            self._at(list(w), prev)
            prev = rec["reached"][k]
        return rec


class FakeService:
    """The hardware service's motion side, without an arm: `motion/run` submissions, a pose, a lease.
    `faults` are consumed one per new request: None moves, "offline" is lost before anything ran, "stalled"
    stops half way and answers with an error (hardware/motion.py)."""
    url = "http://fake"

    def __init__(self, start6, faults=()):
        self.pose = [float(v) for v in start6]
        self.faults = list(faults)
        self.posts, self.submitted, self.jobs = [], [], {}
        self.count, self.stalled_at = 0, None
        self._reached, self._grip = [], None

    # ---- what Client offers ---------------------------------------------------------------------------
    def info(self):
        return dict(kind="simulation", motion=dict(kind="simulation", speed_deg_s=dict(min=3, max=40, default=20)))

    def state(self):
        return dict(t=0.0, readback_deg=list(self.pose), moving=False, lease="fake", grip=self._grip)

    def control(self, owner):
        return Arm(self, owner)

    def json(self, path, body=None, timeout=40):
        path, _, query = path.partition("?")
        if path == "motion/lease":
            return self.state()
        if path == "motion/run" and body is not None:
            self.posts.append(dict(body))
            return self._submit(body)
        if path.startswith("motion/run/"):
            return self.jobs[path.rsplit("/", 1)[1]]
        raise AssertionError(f"unexpected path {path}?{query}")

    # ---- motion/run -----------------------------------------------------------------------------------
    def _target(self, body):
        if body.get("gripper") is not None:
            return [None] * 5 + [None]
        w = (body.get("waypoints_deg") or [None])[-1]
        return list(w) if w is not None else [None] * 5 + [body.get("j6_deg")]

    def _submit(self, body):
        rid = body["request_id"]
        if rid in self.jobs:                       # the same request again: answered, never run twice
            return self.jobs[rid]
        fault = self.faults.pop(0) if self.faults else None
        if fault == "offline":
            raise RemoteError("offline", "断线")     # nothing ran: the board does not know the request yet
        if fault == "stalled":                      # met something half way
            cmd = self._target(body)
            self.pose = [self.pose[j] if v is None else ((self.pose[j] + v) / 2 if j < 5 else v)
                         for j, v in enumerate(cmd)]
            self.stalled_at = list(self.pose)
            self.submitted.append(dict(body, outcome="stalled"))
            run = dict(id=self._new_id(), request_id=rid, state="failed", reached_deg=[list(self.pose)], settle=[],
                       grip=None, timing=dict(total_s=0.0),
                       error=dict(code="stalled", message="遇到阻力", detail=dict(reached_deg=list(self.pose))))
            raise RemoteError("stalled", "遇到阻力", dict(run=run))
        self._apply(body)
        run = dict(id=self._new_id(), request_id=rid, state="done", reached_deg=list(self._reached), settle=[],
                   grip=self._grip, timing=dict(total_s=0.01), error=None)
        self.jobs[rid] = run
        self.submitted.append(dict(body, outcome="done"))
        return run

    def _new_id(self):
        self.count += 1
        return f"m-{self.count:04d}"

    def _apply(self, body):
        self._reached, self._grip = [], None
        if body.get("gripper") is not None:
            action = body["gripper"]
            self.pose[5] = dict(wide=60.0, open=60.0, grip=20.0)[action]
            self._reached, self._grip = [list(self.pose)], "holding" if action == "grip" else "release"
            return
        for w in body.get("waypoints_deg") or [[None] * 5 + [body.get("j6_deg")]]:
            for j, v in enumerate(w[:6]):
                if v is not None:
                    self.pose[j] = float(v)
            self._reached.append(list(self.pose))


class ExecuteTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.sess = FlowSession(Path(self.tmp.name) / "s")
        self.sess.save("located.json", LOCATED)
        ST.build_map(self.sess)
        self.plan = ST.plan(self.sess, dict(pick="b1", to={"table_m": [-0.05, 0.20]}))
        self.assertTrue(self.plan["ok"], self.plan["reasons"])
        self.start6 = list(ST.OBSERVE) + [float(self.plan["task"].get("start_j6", 30))]

    def tearDown(self):
        self.tmp.cleanup()

    def want(self):
        """What the plan means to send, step by step: a move's 5 angles, a gripper step's J6."""
        return [("move", tuple(int(round(v)) for v in s["command"][:5])) if s["kind"] == "move"
                else ("j6", int(round(s["command"][5]))) for s in self.plan["steps"]]

    def test_the_targets_go_out_in_the_plans_order(self):
        want = self.want()
        for mode in ("steps", "continuous"):
            with self.subTest(motion=mode):
                arm = Spike(self.start6)
                r = EX.execute(self.sess, backend=arm, motion=mode)
                self.assertTrue(r["ok"], r.get("stopped"))
                self.assertEqual(arm.targets, want)

    def test_a_continuous_run_is_one_submission_and_every_action_carries_its_speed_and_settle(self):
        arm = Spike(self.start6)
        EX.execute(self.sess, backend=arm, motion="continuous")
        runs = [c for c in arm.calls if c["kind"] == "trajectory"]
        self.assertGreaterEqual(len(runs), 1)
        self.assertTrue(any(c["waypoints"] > 1 for c in runs), arm.calls)     # not one segment per step
        self.assertLess(len(arm.calls), len(self.plan["steps"]))
        settle = dict(threshold_deg=1.5, extra_deg=3.0, tries=2)              # planning_tuning.json execute
        for c in arm.calls:
            self.assertEqual(c["speed"], EX.SPEED_DEG_S, c)                  # speed with the action, not global
            if c["kind"] != "gripper":
                self.assertEqual(c["settle"], settle, c)                     # the board does the correction

    def test_a_lost_connection_asks_again_with_the_same_request_and_moves_once(self):
        svc = FakeService(self.start6, faults=["offline"])
        r = EX.execute(self.sess, backend=EX.Hardware(client=svc))       # execute gives the lease back
        self.assertTrue(r["ok"], r.get("stopped"))
        self.assertGreaterEqual(len(svc.posts), 2)
        self.assertEqual(svc.posts[0]["request_id"], svc.posts[1]["request_id"])   # the same request, twice
        rid = svc.posts[0]["request_id"]
        self.assertEqual(sum(1 for s in svc.submitted if s["request_id"] == rid), 1)   # run once
        self.assertEqual(svc.submitted[0]["outcome"], "done")

    def test_a_stall_leaves_the_arm_at_its_readback_and_sends_nothing_more(self):
        svc = FakeService(self.start6, faults=[None, "stalled"])
        hw = EX.Hardware(client=svc)
        with self.assertRaises(RemoteError) as caught:
            EX.execute(self.sess, backend=hw)
        self.assertEqual(caught.exception.code, "stalled")
        self.assertEqual(len(svc.posts), 2)                    # the stalled step, and nothing after it
        self.assertEqual(svc.pose, svc.stalled_at)             # the arm stays where it read back
        self.assertNotEqual(svc.stalled_at[:5], self.start6[:5])
        rows = [json.loads(line) for line in self.sess.file("execution.jsonl").read_text().splitlines()]
        fault = next(row for row in rows if row["event"] == "execution_fault")
        self.assertIn("stalled", fault["reason"])
        self.assertEqual([row for row in rows if row["event"] == "step" and row.get("problem")], [])

    def test_the_arm_must_stand_at_the_plans_start(self):
        with self.assertRaises(RuntimeError) as caught:
            EX.execute(self.sess, backend=EX.DryRun([60, 90, 30, 30, 92, 30]))
        self.assertIn("plan again from here", str(caught.exception))


if __name__ == "__main__":
    unittest.main()
