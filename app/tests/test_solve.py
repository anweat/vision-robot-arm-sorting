"""The computing module (src/solve): what it may import, that its results go through JSON, and that a drawn scan comes
back as the blocks that were drawn."""
import ast
import json
import math
import random
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))
import solve  # noqa: E402
import dofbot_kinematics as kin  # noqa: E402
import fk_batch  # noqa: E402
import workspace  # noqa: E402
from camera_model import ArmCamera  # noqa: E402
from map_registration import TableMap, load_intrinsics  # noqa: E402
from perception import bins, blocks  # noqa: E402
from perception.paths import Guard  # noqa: E402
from perception.scan import Scan  # noqa: E402
from planning import tuning  # noqa: E402

PACKAGES = ("solve", "perception", "planning", "spatial", "vision")
NETWORK = {"urllib", "socket", "requests", "http", "serial", "smbus"}
# still reading the environment: the map, the tuning file and two debug switches go into the parameters (doc 54, step 4)
ENVIRONMENT = {"planning/checks.py", "planning/config.py", "planning/grasp.py", "planning/tuning.py",
               "spatial/map_registration.py"}
GESTURE = "vision/gesture.py"        # the gesture program: runs with the board's models, asks the console for pictures


class ImportRuleTest(unittest.TestCase):
    def test_computing_depends_only_on_computing(self):
        home = {f.stem: f.parent.name for f in SRC.rglob("*.py")}
        folders = {d.name for d in SRC.iterdir() if d.is_dir()}
        bad, env = [], set()
        for f in (f for p in PACKAGES for f in (SRC / p).rglob("*.py")):
            name = f.relative_to(SRC).as_posix()
            for n in ast.walk(ast.parse(f.read_text(encoding="utf-8"))):
                mods = ([a.name for a in n.names] if isinstance(n, ast.Import) else
                        [n.module or ""] if isinstance(n, ast.ImportFrom) and not n.level else [])
                for root in (m.split(".")[0] for m in mods):
                    at = root if root in folders else home.get(root)
                    if (at and at not in PACKAGES) or (root in NETWORK and name != GESTURE):
                        bad.append(f"{name} imports {root}")
                if isinstance(n, ast.Attribute) and n.attr in ("environ", "getenv"):
                    env.add(name)
        self.assertEqual(bad, [])
        self.assertEqual(env - ENVIRONMENT, set())


class ArraysMatchScalarsTest(unittest.TestCase):
    def setUp(self):
        rnd = random.Random(3)
        self.q = [[rnd.uniform(0, 180), *(rnd.uniform(-10, 180) for _ in range(3))] for _ in range(200)]

    def test_kinematics(self):
        fk, mount = fk_batch.forward(self.q), fk_batch.mount_pose(self.q)
        for i, q in enumerate(self.q):
            one = kin.forward(q)
            np.testing.assert_allclose(fk["tip"][i], one["tip"], atol=1e-9)
            np.testing.assert_allclose(fk["servo5"][i], one["servo5"], atol=1e-9)
            np.testing.assert_allclose(mount[i], kin.camera_mount_pose(q), atol=1e-9)

    def test_platform(self):
        g = Guard.from_limits()
        got = g.platform_clearance(self.q)
        for i, q in enumerate(self.q):
            self.assertAlmostEqual(got[i], workspace.platform_clearance(q, g.keep_out), places=9)


class LookTest(unittest.TestCase):
    def test_the_whole_block_is_in_frame_and_an_obstacle_changes_the_way(self):
        here = [90, 105, 5, 5, 92]
        q = solve.look_pose([0.03, 0.22], here)
        self.assertTrue(all(isinstance(v, int) for v in q))
        k, _ = load_intrinsics()
        cam = np.linalg.inv(ArmCamera().base_T_cam(q + [90]))
        z = Guard.from_limits().table_z
        for x in (0.015, 0.045):
            for y in (0.205, 0.235):
                for up in (0, 0.03):
                    p = cam @ [x, y, z + up, 1]
                    u, v = k[0, 0] * p[0] / p[2] + k[0, 2], k[1, 1] * p[1] / p[2] + k[1, 2]
                    self.assertTrue(20 <= u <= 620 and 20 <= v <= 460)
        self.assertIsNone(solve.look_pose([0.0, -0.30], here))
        tip = kin.forward(q)["tip"]
        wall = ([[1, 0], [0, 1]], [tip[0], tip[1], tip[2]], [0.02, 0.02, 0.02])
        self.assertNotEqual(solve.look_pose([0.03, 0.22], here, [wall]), q)


def draw(readback, cubes) -> np.ndarray:
    """What the wrist camera would see: the map's codes on white paper, cubes [(map x, y, yaw deg, BGR)]."""
    table, (k, dist) = TableMap(), load_intrinsics()
    p = ArmCamera().pose_in_map(readback, table)
    rv, _ = cv2.Rodrigues(p.R)
    img = np.full((480, 640, 3), 235, np.uint8)

    def face(points, colour):
        cam = np.asarray(points, float) @ p.R.T + p.t
        if (cam[:, 2] < 0.03).any():
            return
        uv, _ = cv2.projectPoints(np.asarray(points, float).reshape(-1, 1, 3), rv, p.t, k, dist)
        uv = uv.reshape(-1, 2)
        if np.abs(uv).max() < 5000:
            cv2.fillConvexPoly(img, np.round(uv * 16).astype(np.int32), colour, cv2.LINE_AA, 4)
    codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i, c in table.layout.items():
        bits = cv2.aruco.generateImageMarker(codes, int(i), 6)
        tl, tr, br, bl = (np.array([*v, 0.0]) for v in c)
        face([tl, tr, br, bl], (0, 0, 0))
        for row in range(6):
            for col in range(6):
                if bits[row, col]:
                    at = [tl + (tr - tl) * (col + a) / 6 + (bl - tl) * (row + b) / 6 for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
                    face(at, (235, 235, 235))
    centre = -p.R.T @ p.t
    for x, y, yaw, colour in cubes:
        a = math.radians(yaw)
        ring = [np.array([x + math.cos(a) * u - math.sin(a) * v, y + math.sin(a) * u + math.cos(a) * v, 0.0])
                for u, v in ((-.015, -.015), (.015, -.015), (.015, .015), (-.015, .015))]
        up = np.array([0, 0, 0.03])
        for j in range(4):
            g, h = ring[j], ring[(j + 1) % 4]
            mid = (g + h) / 2
            if np.dot(centre - mid, mid - [x, y, 0]) > 0:
                face([g, h, h + up, g + up], tuple(int(c * 0.7) for c in colour))
        face([r + up for r in ring], colour)
    return img


class SceneTest(unittest.TestCase):
    POSES = ([90, 105, 5, 5, 92, 30], [78, 105, 5, 5, 92, 30], [102, 105, 5, 5, 92, 30], [90, 118, 0, 0, 92, 30])

    @classmethod
    def setUpClass(cls):
        table = TableMap()
        cls.spots = [(-0.045, 0.135, 20.0, (40, 40, 210)), (0.055, 0.15, -10.0, (40, 170, 40))]
        cls.views = [dict(image=draw(q, cls.spots), readback=q, detections=[]) for q in cls.POSES]
        cls.table = table

    def test_drawn_blocks_come_back(self):
        got = solve.scene(self.views, bins="bins_acrylic_v2_pair")
        json.dumps(got)
        found = [o for o in got["objects"] if o["kind"] == "block"]
        self.assertEqual(len(found), 2, found)
        for x, y, yaw, _ in self.spots:
            want = self.table.map_to_base([x, y, 0])[:2]
            o = min(found, key=lambda o: math.dist(o["centre_m"], want))
            self.assertLess(math.dist(o["centre_m"], want), 0.004)
            self.assertLess(abs((o["yaw_deg"] - yaw + 45) % 90 - 45), 4)
        self.assertEqual([o["source"] for o in got["objects"] if o["kind"] == "bin"], ["planned", "planned"])

    def test_the_same_pictures_are_not_worked_out_twice(self):
        from unittest.mock import patch
        first = solve.scene(self.views)
        first["objects"].clear()                       # the caller may do as it likes with a result
        with patch.object(blocks, "_build", side_effect=AssertionError("again")):
            again = solve.scene(self.views)
        self.assertEqual(len(again["objects"]), 2)
        moved = [dict(v, readback=[v["readback"][0] + 1, *v["readback"][1:]]) for v in self.views]
        with patch.object(blocks, "_build", side_effect=RuntimeError("worked out")), self.assertRaises(RuntimeError):
            solve.scene(moved)

    def test_a_sticker_read_as_a_code_moves_nothing(self):
        clean = Scan(views=self.views)
        clean.register()
        seen = set(clean.markers[0])
        false = next(i for i in self.table.layout if i not in set().union(*clean.markers))
        img = self.views[0]["image"].copy()
        codes = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        img[10:100, 10:100] = 235
        img[20:90, 20:90] = cv2.aruco.generateImageMarker(codes, int(false), 70)[..., None]
        fooled = Scan(views=[dict(self.views[0], image=img), *self.views[1:]])
        fooled.register()
        self.assertIn(false, fooled.markers[0])
        self.assertTrue(seen - {false} and false not in fooled._bundle.used[0])
        for a, b in zip(clean.camera_poses(), fooled.camera_poses()):
            self.assertLess(np.linalg.norm(a.centre - b.centre), 0.004)

    def test_height_views(self):
        views = [dict(v, detections=self.boxes(v["readback"])) for v in self.views]
        poses = solve.height_views(views, self.POSES[0], max_views=2)
        json.dumps(poses)
        self.assertTrue(poses)
        stacked = solve.scene(views, stacked=True)
        json.dumps(stacked)
        self.assertEqual([o["level"] for o in stacked["objects"]], [0, 0])

    def boxes(self, readback):
        p, (k, dist) = ArmCamera().pose_in_map(readback, self.table), load_intrinsics()
        out = []
        for x, y, yaw, _ in self.spots:
            a = math.radians(yaw)
            pts = np.array([[x + math.cos(a) * u - math.sin(a) * v, y + math.sin(a) * u + math.cos(a) * v, z]
                            for u in (-.015, .015) for v in (-.015, .015) for z in (0, .03)])
            uv = cv2.projectPoints(pts, cv2.Rodrigues(p.R)[0], p.t, k, dist)[0].reshape(-1, 2)
            (x0, y0), (x1, y1) = uv.min(0).clip(0), uv.max(0)
            x1, y1 = min(x1, 639), min(y1, 479)
            if x1 - x0 > 25 and y1 - y0 > 25:
                out.append(dict(category="kitchen", conf=0.9, bbox=[round(float(v)) for v in (x0, y0, x1, y1)]))
        return out


class PlanTest(unittest.TestCase):
    def setUp(self):
        self.t = tuning.load()
        block = dict(kind="block", size_m=[0.03] * 3, yaw_deg=10.0, sigma_xy_m=0.002, sigma_yaw_deg=3.0)
        self.located = dict(objects=[dict(block, id=1, name="b1", centre_m=[0.02, 0.21])]
                            + bins.as_objects(bins.BinSet("bins_acrylic_v2_pair"), self.t, 2))

    def test_plan_and_correct_go_through_json(self):
        m = solve.collision_map(self.located)
        p = json.loads(json.dumps(solve.plan(m, dict(pick="b1", to=dict(bin="bin3"), start=[90, 105, 5, 5, 92]))))
        self.assertTrue(p["ok"], p["reasons"])
        down = [s for s in p["steps"] if s["plan"] == "place" and s["kind"] != "gripper"]
        before = next(i for i, s in enumerate(p["steps"]) if s["plan"] == "place" and s["kind"] == "gripper")
        cmd = p["steps"][before - 1]["command"] if down else None
        exact = solve.correct(p, m, cmd, cmd[:5])
        self.assertIsNone(exact["goal"])
        short = [cmd[0], cmd[1] + 1.0, *cmd[2:5]]
        r = json.loads(json.dumps(solve.correct(p, m, cmd, short)))
        self.assertGreater(math.hypot(*r["error_mm"]), 2)
        if r["goal"] is not None:
            self.assertLess(math.hypot(*solve.correct(p, m, cmd, r["goal"])["error_mm"]), 1)

    def test_no_way_says_why(self):
        p = solve.plan(solve.collision_map(self.located), dict(pick="b1", to=dict(table_m=[0.0, 0.05])))
        self.assertFalse(p["ok"])
        self.assertTrue(p["reasons"])


if __name__ == "__main__":
    unittest.main()
