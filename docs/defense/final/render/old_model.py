"""旧的固定连杆模型（app/src/spatial/workspace.py 的外形参数），与点云同一姿态、同一视角。
用法：uv run --with numpy --with 'opencv-python<5' python old_model.py <场景目录>"""
from common import *   # noqa: F401,F403
import dofbot_kinematics as kin
import workspace as WS

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
d3, cfg = GR.contact(), WS.DEFAULTS
q = V.solve_tcp([0, 0.20, TABLE + 0.018], 150, 92.0, d3) + [92.0]
fk = kin.forward(q[:4])
pts = [np.array(p, float) for p in ([0, 0, cfg["platform_min_z_m"]], fk["shoulder"], fk["elbow"], fk["wrist"], fk["servo5"])]
T = np.array(kin.servo5_pose(q))
z = T[:3, 2]


def seg_box(a, b, w, color, alpha):
    c = T[:3, 3] + z * (a + b) / 2
    return dict(kind="box", c=list(c), half=[w, w, (b - a) / 2], rot=T[:3, :3].tolist(), yaw=0, color=color, alpha=alpha, bevel=0.001)


ang = np.linspace(0, 2 * np.pi, 72, endpoint=False)
r = cfg["platform_radius_m"]
items = [dict(kind="prism", poly=[[r * math.cos(a), r * math.sin(a)] for a in ang], z0=TABLE, z1=cfg["platform_min_z_m"], color="AEBACB", alpha=1.0, bevel=0.002)]
items += paper() + [cube(0, 0.20)]
items += [tube([a, b], NAVY, 0.005) for a, b in zip(pts, pts[1:])] + [ball(p, CYAN, 0.010) for p in pts[1:]]
items += [tube([T[:3, 3], T[:3, 3] + z * kin.GRIPPER], RED, 0.003),
          seg_box(-cfg["servo_back_m"], cfg["servo_length_m"], cfg["servo_half_width_m"], GREY, 0.45),
          seg_box(cfg["servo_length_m"], kin.GRIPPER, cfg["finger_half_width_m"], ORANGE, 0.45)]
write_scene(out / "arm_old.json", items, dict(loc=(0.62, -0.10, 0.36), at=(0, 0.09, 0.085), lens=62))
