"""扫描视角的相机位置与视线：现有 8 个视角（蓝）与 stack.plan_views 为分辨层高选出的视角（橙）。"""
from common import *   # noqa: F401,F403
sys.path.insert(0, str(SRC / "pipeline"))
from camera_model import ArmCamera                   # noqa: E402
import field_scan as FS                              # noqa: E402
import stack_scan as SS                              # noqa: E402


def items(tx, ty):
    cam = ArmCamera()
    top = np.array([tx, ty, TABLE + 0.06])
    T = np.eye(4); T[:3, 3] = [0.0, 0.0675, TABLE]
    views = [list(p[:4]) for p in FS.SCAN_POSES]
    origin = [cam.base_T_cam(q + [92])[:3, 3] for q in views]
    # 三种层高假设：顶块真实在第 1 层（底面 3 cm），沿平均视线投到其余层
    o = np.mean(origin, 0)
    levels = []
    for lv in range(3):
        z = TABLE + 0.03 * lv + 0.015
        s = (z - o[2]) / (TABLE + 0.045 - o[2])
        p = o + (np.array([tx, ty, TABLE + 0.045]) - o) * s
        levels.append([p[0], p[1] - 0.0675])
    cols = [dict(levels=levels)]
    new = SS.plan_views(cols, T, views[-1])
    out, info = [], dict(n=len(views), new=[{k: v for k, v in n.items() if not isinstance(v, (list, dict)) or k in ("pose", "q")} for n in new], levels=levels)
    poses = [(q, BLUE) for q in views] + [((n.get("pose") or n.get("q"))[:4], ORANGE) for n in new]
    ang = []
    for q, col in poses:
        M = cam.base_T_cam(list(q) + [92])
        c = M[:3, 3]
        ang.append((round(float(np.degrees(np.arcsin((c[2] - top[2]) / np.linalg.norm(c - top)))), 1), col == BLUE))
        out.append(tube([c, top], col, 0.0007 if col == BLUE else 0.0012, 0.75))
        s = 0.022
        cor = [M[:3, :3] @ np.array([a * s * .33, b * s * .25, s]) + c for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for i in range(4):
            out += [tube([c, cor[i]], col, 0.0008), tube([cor[i], cor[(i + 1) % 4]], col, 0.0008)]
        out.append(ball(c, col, 0.0032))
    info["elevation_deg"] = ang
    return out, info
