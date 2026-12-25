"""算出各张三维图的场景（姿态、点云、路径、放置位姿都由项目规划代码解出），写成 JSON 给 render_blender.py。
用法：uv run --with numpy --with 'opencv-python<5' python scenes.py <场景目录>"""
from common import *   # noqa: F401,F403
from planning import grasp as G, planner as P, release as R, route as RT, scene as S, tuning as PT
from planning.collision_map import CollisionMap

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
t = PT.default()
d3, wide = GR.contact(), GR.OPENINGS[0].delta
info = {}


def solve(x, y, pitch, delta=d3, lift=0.018, j5=92.0):
    q = V.solve_tcp([x, y, TABLE + lift], pitch, j5, delta)
    assert q, (x, y, pitch)
    return q + [j5]


# 1–2 同一抓取姿态：网格与碰撞点云
q = solve(0, 0.20, 150)
cam = dict(loc=(0.62, -0.10, 0.36), at=(0, 0.09, 0.085), lens=62)
base = [platform()] + paper() + [cube(0, 0.20)]
write_scene(out / "arm_mesh.json", base + arm_mesh(q, d3), cam)
write_scene(out / "arm_cloud.json", base + arm_cloud(q, d3) + arm_mesh(q, d3, 0.10, "8A97AB"), cam)
info["arm"] = dict(q=q, links=len(B.links(q[:4])), gripper=len(GR._link_points(d3, ("fingers", "links", "static"))))

# 3 夹爪四连杆：张开与夹住，同一 J5 轴高度并排（正交正视）
items = []
for dx, delta in ((0.06, wide), (-0.06, d3)):
    for n, (v, f) in meshes().items():
        if n in WM.LINKS:
            continue
        p = move_part(n, v, delta) * [1, 1, -1] + [dx, 0, 0]          # 手指朝下
        used, inv = np.unique(f, return_inverse=True)
        items.append(dict(kind="mesh", v=p[used], f=inv.reshape(-1, 3)[:, ::-1], color=COL[n.split("_")[0]], alpha=1.0))
    z = -gg.pad_centre_link(delta)[2]
    items.append(tube([(dx - 0.052, 0.04, z), (dx + 0.052, 0.04, z)], RED, 0.0006))
    if delta == d3:
        items.append(box((dx, gg.pad_centre_link(delta)[1], z), (0.015,) * 3, 0, CYAN))
info["gripper"] = dict(open_z_mm=gg.pad_centre_link(wide)[2] * 1000, grip_z_mm=gg.pad_centre_link(d3)[2] * 1000,
                       open_gap_mm=gg.gap_for_delta(wide) * 1000)
write_scene(out / "gripper_fourbar.json", items, dict(loc=(0, 1.0, -0.055), at=(0, 0, -0.055), ortho=0.25), (1700, 1000), False)

# 4 绕障：墙挡在两个低位姿之间
wall = S.box_on_table(0.0, 0.19, 0.02, 0.10, 0.10, name="wall")
w = K.World(CollisionMap.from_boxes([wall], TABLE), t)
a, b = solve(-0.10, 0.18, 150, wide, 0.05), solve(0.10, 0.18, 150, wide, 0.05)
a[0], b[0] = V.solve_tcp([-0.10, 0.18, TABLE + .05], 150, 92, wide)[0], V.solve_tcp([0.10, 0.18, TABLE + .05], 150, 92, wide)[0]
r = RT.plan_route(w, a, b, wide)
print("route", r.ok, r.method, r.reason, r.stats, len(r.legs))
info["route"] = dict(ok=r.ok, method=r.method, legs=len(r.legs), stats=r.stats)


def sweep(p, q_, n=24):
    return [GR.pad_centre([p[i] + (q_[i] - p[i]) * k / n for i in range(5)], wide) for k in range(n + 1)]


items = [platform()] + paper() + [box(wall.centre, wall.half, 0, "9AA8BC", 0.9)]
if r.ok:
    way = [a] + r.legs
    path = [p for u, v in zip(way, way[1:]) for p in sweep(u, v)]
    items += [tube(path, "2E9E5B", 0.0022), tube(sweep(a, b), RED, 0.0018)]
    items += [ball(GR.pad_centre(k, wide), "2E9E5B", 0.005) for k in way]
    items += arm_cloud(way[len(way) // 2], wide) + arm_mesh(way[len(way) // 2], wide, 0.10, "8A97AB")
    items += arm_mesh(a, wide, 0.16, "8A97AB", True) + arm_mesh(b, wide, 0.16, "8A97AB", True)
write_scene(out / "route_astar.json", items, dict(loc=(0.34, 0.80, 0.42), at=(0, 0.11, 0.10), lens=50))

# 5 三层叠放：从桌面抓起第三块，解出放到两层塔顶的位姿
tx, ty = 0.02, 0.20
blocks = [S.Box("block", "b1", (tx, ty, TABLE + .015), (.015,) * 3), S.Box("block", "b2", (tx, ty, TABLE + .045), (.015,) * 3),
          S.Box("block", "b3", (-0.09, 0.17, TABLE + .015), (.015,) * 3)]
m = CollisionMap.from_boxes(blocks, TABLE)
w = K.World(m, t)
why = []
grasps = G.candidates(w, G.Target.from_map(m, 3), explain=why)
rel = None
for g in grasps:
    held = GR.held_from_grasp(g.grasp + ([] if len(g.grasp) > 4 else [g.j5]), block_centre=blocks[2].centre)
    dest = R.Destination(tx, ty, 0.0, support_z=TABLE + 0.06, support=blocks[1], support_label=2)
    rs = R.candidates(w.without(3), g.grasp + ([] if len(g.grasp) > 4 else [g.j5]), held, dest, explain=why)
    if rs:
        rel = rs[0]
        break
print("stack", rel and rel.to_dict(TABLE), why[:4] if rel is None else "")
info["stack"] = rel.to_dict(TABLE) if rel else why[:6]
if rel:
    q = list(rel.pose) if len(rel.pose) > 4 else list(rel.pose) + [rel.j5]
    c, rot = GR.held_base(q, held)
    top = dict(kind="box", c=list(c), half=[.015] * 3, rot=rot, yaw=0, color=CYAN, alpha=1.0, bevel=0.0012)
    tower = [cube(tx, ty, 0, 0, RED), cube(tx, ty, 1, 0, ORANGE), top]
    cam = dict(loc=(0.66, 0.0, 0.30), at=(0.005, 0.11, 0.115), lens=60)
    arm = [dict(i, color="6B7A90") if i["color"] == ORANGE else i for i in arm_mesh(q, d3)]
    write_scene(out / "stack_place.json", [platform()] + paper() + tower + arm, cam)
    # 坐标系特写：夹爪坐标系 与 方块坐标系
    T5 = B.link5(q)
    axes = []
    pad = np.array(GR.pad_centre(q, d3))
    for o, M, L in ((pad, T5[:3, :3], 0.034), (np.array(c), np.array(rot), 0.034)):
        for i, col in enumerate(("D43D2A", "2E9E5B", "1D6FA9")):
            axes.append(tube([o, o + M[:, i] * L], col, 0.0009))
    ghost = [dict(i, alpha=0.28) for i in arm_mesh(q, d3, only_gripper=True)]
    top2 = dict(top, alpha=0.35)
    info["held"] = dict(block_minus_pad_mm=((np.array(c) - pad) * 1000).tolist())
    write_scene(out / "stack_frames.json", [cube(tx, ty, 1, 0, ORANGE), cube(tx, ty, 0, 0, RED), top2] + ghost + axes,
                dict(loc=(0.36, 0.05, 0.16), at=(tx, ty - 0.01, 0.075), lens=70), (1300, 1300))

# 6 视角几何：现有扫描视角 与 为测高规划的视角
import kinematics_views as KV                       # noqa: E402
items, vi = KV.items(tx, ty)
info["views"] = vi
write_scene(out / "scan_views.json", [platform()] + paper() + [cube(tx, ty, 0, 0, RED), cube(tx, ty, 1, 0, ORANGE)] + items,
            dict(loc=(0.66, 0.06, 0.24), at=(0, 0.14, 0.095), lens=62))
(out.parent / "scene_info.json").write_text(json.dumps(info, default=dump, ensure_ascii=False, indent=1))
print(json.dumps(info, default=dump, ensure_ascii=False)[:2500])
