"""结题答辩配图的公共部分：路径、机械臂网格与点云（全部取自项目自己的模型和规划代码）。"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
FIGS = HERE.parent / "figures"
SRC = ROOT / "app" / "src"
sys.path[:0] = [str(SRC), str(SRC / "spatial"), str(SRC / "vision"), str(ROOT / "dev" / "sim")]

import planning                                      # noqa: E402,F401
from planning import body as B, checks as K, config as C, gripper as GR, solver as V   # noqa: E402
import gripper_geometry as gg                        # noqa: E402
import platform_model as PM                          # noqa: E402
import web_meshes as WM                              # noqa: E402

NAVY, BLUE, CYAN, ORANGE, RED, GREY = "133878", "1D6FA9", "36AFCE", "C96A0B", "B74919", "8A97AB"
TABLE = C.TABLE_Z
_M = {}


def meshes():
    """{部件: (顶点, 面)}，课程 STL 原始网格；link5 按四连杆拆成可动部件。"""
    if not _M:
        for n in WM.LINKS:
            v, f = WM.weld(WM.read_stl(WM.STL_DIR / f"{n}.STL"))
            if n == "link5":
                for part, faces in WM.gripper_parts(v, f).items():
                    _M[part] = (v, faces)
            else:
                _M[n] = (v, f)
    return _M


def move_part(name, v, delta):
    """夹爪部件在连杆角变化 delta 下的位置（link5 坐标系），与 gripper_geometry.points_link 相同。"""
    if name in ("static",):
        return v
    kind, side = name.split("_")
    s = gg.load()["sides"][side]
    if kind == "finger":
        return v + [gg._side_dx(s, delta), 0, gg._side_dz(s, delta)]
    px, pz = s["g_upper_m"] if kind == "upper" else s["g_lower_m"]
    a = math.radians(s["sign"] * delta)
    x, z = v[:, 0] - px, v[:, 2] - pz
    return np.stack([px + x * math.cos(a) + z * math.sin(a), v[:, 1], pz - x * math.sin(a) + z * math.cos(a)], 1)


COL = {"base_link": "3A4558", "link1": "C3CBD6", "link2": NAVY, "link3": NAVY, "link4": "C3CBD6", "static": "4A5568",
       "finger": ORANGE, "upper": "9FB0C6", "lower": "9FB0C6"}


def arm_mesh(q5, delta, alpha=1.0, color=None, only_gripper=False):
    out, frames, T5 = [], B.link_frames(q5[:4]), B.link5(q5)
    for n, (v, f) in meshes().items():
        if n in WM.LINKS:
            if only_gripper:
                continue
            T = np.eye(4) if n == "base_link" else frames[B.LINKS.index(n)]
            p = v @ T[:3, :3].T + T[:3, 3]
        else:
            p = move_part(n, v, delta) @ T5[:3, :3].T + T5[:3, 3]
        used, inv = np.unique(f, return_inverse=True)
        out.append(dict(kind="mesh", v=p[used], f=inv.reshape(-1, 3), color=color or COL[n if n in COL else n.split("_")[0]], alpha=alpha))
    return out


def arm_cloud(q5, delta, r=0.0011, held=None):
    fingers = np.array(GR._link_points(delta, ("fingers",)))
    rest = np.array(GR._link_points(delta, ("links", "static")))
    T = B.link5(q5)
    place = lambda p: p @ T[:3, :3].T + T[:3, 3]
    out = [dict(kind="cloud", p=B.links(q5[:4]), color=BLUE, r=r), dict(kind="cloud", p=place(rest), color=GREY, r=r),
           dict(kind="cloud", p=place(fingers), color=ORANGE, r=r)]
    return out


def box(c, half, yaw=0.0, color=CYAN, alpha=1.0, bevel=0.0012):
    return dict(kind="box", c=list(c), half=list(half), yaw=yaw, color=color, alpha=alpha, bevel=bevel)


def cube(x, y, level=0, yaw=0.0, color=CYAN, alpha=1.0):
    return box((x, y, TABLE + 0.015 + 0.03 * level), (0.015,) * 3, yaw, color, alpha)


def tube(pts, color, r=0.0015, alpha=1.0):
    return dict(kind="tube", p=[list(map(float, p)) for p in pts], color=color, r=r, alpha=alpha)


def ball(p, color, r=0.004):
    return dict(kind="cloud", p=np.array([p], float), color=color, r=r)


def platform(alpha=1.0):
    cfg = PM.load()
    return dict(kind="prism", poly=PM.outline_polygon(cfg), z0=TABLE, z1=cfg["top_z_m"], color="AEBACB", alpha=alpha, bevel=0.012)


def paper():
    """A4 地图：纸面与 map_a4_v4 的二维码（真实图案）。"""
    import cv2
    cfg = json.loads((ROOT / "app" / "config" / "map_a4_v4.json").read_text())
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    v, f = [], []
    for i, cor in cfg["layout_m"].items():
        bits = cv2.aruco.generateImageMarker(d, int(i), 6)
        tl, tr, _, bl = [np.array(c) for c in cor]
        for r in range(6):
            for c in range(6):
                if bits[r, c] < 128:
                    n = len(v)
                    for a, b in ((r, c), (r + 1, c), (r + 1, c + 1), (r, c + 1)):
                        q = tl + (tr - tl) * b / 6 + (bl - tl) * a / 6
                        v.append([q[0], q[1] + 0.0675, TABLE + 0.0001])
                    f.append([n, n + 1, n + 2, n + 3])
    return [box((0, 0.0675 + 0.105, TABLE - 0.0006), (0.1485, 0.105, 0.0004), 0, "F4F6F9", 1, 0),
            dict(kind="mesh", v=v, f=f, color="1B2433", alpha=1.0)]


def dump(obj):
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    raise TypeError(type(obj))


def write_scene(path, items, cam, size=(1600, 1100), ground=True):
    Path(path).write_text(json.dumps(dict(items=items, cam=cam, size=size, ground=ground, table=TABLE), default=dump))
    print("scene", Path(path).name, len(items))
