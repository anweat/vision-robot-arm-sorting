"""二维结果图：反算几何、可抓范围、轮廓反算、视差、分层高度图。数字全部由项目代码现算。
用法：uv run --with numpy --with matplotlib --with 'opencv-contrib-python<5' --with pyyaml --with onnxruntime python charts.py"""
from common import *   # noqa: F401,F403
import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.colors import ListedColormap
from matplotlib.patches import Arc, Polygon, Rectangle
import dofbot_kinematics as kin
from planning.collision_map import CollisionMap
from planning import scene as S

fm.fontManager.addfont("/System/Library/Fonts/Hiragino Sans GB.ttc")
plt.rcParams.update({"font.family": "Hiragino Sans GB", "font.size": 15, "axes.edgecolor": "#8A97AB", "axes.unicode_minus": False,
                     "axes.spines.top": False, "axes.spines.right": False, "text.color": "#1B2433", "mathtext.fontset": "cm"})
H = lambda c: "#" + c
d3 = GR.contact()
nums = {}


def save(f, name, **k):
    f.savefig(FIGS / f"{name}.png", dpi=170, bbox_inches="tight", facecolor="white", **k)
    plt.close(f)
    print("chart", name)


# ---------------------------------------------------------------- 1 反算几何（正前方 20 cm，俯仰 150°）
q = V.solve_tcp([0, .20, TABLE + .018], 150, 92, d3) + [92.0]
fk = kin.forward(q[:4])
P = {k: np.array([fk[k][1], fk[k][2]]) * 100 for k in ("shoulder", "elbow", "wrist", "servo5", "tip")}
pad = np.array(GR.pad_centre(q, d3))[[1, 2]] * 100
plt.rcParams["font.size"] = 21      # 图在页面上会缩小，字号放大
f, ax = plt.subplots(figsize=(9.4, 6.6))
pts = np.concatenate([B.links(q[:4]), B.gripper(q, d3)[0]]) * 100
ax.scatter(pts[:, 1], pts[:, 2], s=5, c="#C3CEDD", lw=0, zorder=1)
ax.axhline(TABLE * 100, color="#5A6678", lw=2)
ax.add_patch(Rectangle((-6, TABLE * 100), 14, 7.6 - TABLE * 100, fc="#E6EBF3", ec="none", zorder=0))
ax.text(1, 2.6, "底座", ha="center", color="#5A6678")
ax.add_patch(Rectangle((18.5, TABLE * 100), 3, 3, fc=H(CYAN), ec="none", alpha=.55, zorder=0))
ax.add_patch(Polygon([P["shoulder"], P["elbow"], P["wrist"]], fc=H(ORANGE), alpha=.16, ec="none", zorder=2))
ax.plot(*zip(P["shoulder"], P["wrist"]), "--", color=H(ORANGE), lw=2, zorder=3)
ax.plot(*zip(P["shoulder"], P["elbow"], P["wrist"]), color=H(NAVY), lw=5, solid_capstyle="round", zorder=3)
ax.plot(*zip(P["wrist"], P["tip"]), color=H(BLUE), lw=5, solid_capstyle="round", zorder=3)
for k in ("shoulder", "elbow", "wrist"):
    ax.plot(*P[k], "o", ms=12, mfc="white", mec=H(NAVY), mew=3, zorder=4)
ax.plot(*pad, "o", ms=11, color=H(RED), zorder=5)
ax.annotate("抓取点：指垫中心", pad, (17.2, 7.6), color=H(RED), fontsize=21, arrowprops=dict(arrowstyle="-", color=H(RED)))
ax.text(P["shoulder"][0] - .9, P["shoulder"][1] - .2, "J2", ha="right", color=H(NAVY), fontsize=23)
ax.text(P["elbow"][0] - .6, P["elbow"][1] + .9, "J3", ha="right", color=H(NAVY), fontsize=23)
ax.text(P["wrist"][0] + .8, P["wrist"][1] + .7, "J4", color=H(NAVY), fontsize=23)
mid = lambda a, b: (P[a] + P[b]) / 2
ax.text(*(mid("shoulder", "elbow") + [-.9, .4]), "8.3 cm", ha="right", color=H(NAVY))
ax.text(*(mid("elbow", "wrist") + [0, 1.6]), "8.3 cm", ha="center", color=H(NAVY))
ax.text(*(mid("shoulder", "wrist") + [1.2, -1.4]), "$d$", color=H(ORANGE), fontsize=30)
x, y = P["wrist"]
ax.plot([x, x], [y, y + 4.6], ":", color="#5A6678", lw=1.6)
ax.add_patch(Arc((x, y), 6.4, 6.4, theta1=-60, theta2=90, color="#5A6678", lw=1.6))
ax.text(x + 3.5, y + .8, "俯仰 150°", color="#5A6678")
ax.set_aspect("equal"); ax.set_xlim(-6.5, 33); ax.set_ylim(-2, 25)
ax.set_xlabel("水平距离（cm）"); ax.set_ylabel("高度（cm）")
save(f, "ik_geometry")
nums["ik"] = q

# ---------------------------------------------------------------- 2 可抓范围：每个桌面位置可用的俯仰角个数
cfg = PM.load()
rs = np.arange(.09, .345, .005)
sol = {}
for r in rs:
    sol[round(r, 3)] = [(p, qq) for p in range(80, 201, 3) if (qq := V.solve_tcp([0, r, TABLE + .018], p, 92, d3)) is not None
                        and all(C.LIMITS[j][0] <= qq[j - 1] <= C.LIMITS[j][1] for j in (2, 3, 4))]
az = np.arange(-80, 81, 4)
N = {k: np.zeros((len(rs), len(az))) for k in ("reach", "fixed", "mesh")}
near = ("link3", "link4")
for i, r in enumerate(rs):
    for j, a in enumerate(az):
        for p, qq in sol[round(r, 3)]:
            q1 = [90 - a] + list(qq[1:4])
            N["reach"][i, j] += 1
            body = np.concatenate([B.gripper(q1 + [92], d3)[0], B.links(q1, 1, near)])
            ok = float((-PM.depth(body[:, 0], body[:, 1], body[:, 2], cfg)).min()) >= .003 and body[:, 2].min() > TABLE
            N["mesh"][i, j] += ok
            N["fixed"][i, j] += ok and 130 <= p <= 170
f, axs = plt.subplots(1, 2, figsize=(13.6, 5.6), sharey=True)
plt.rcParams["font.size"] = 23
cm = plt.get_cmap("Blues")
A, R_ = np.meshgrid(np.radians(az), rs * 100)
X, Y = R_ * np.sin(A), R_ * np.cos(A)
top = N["mesh"].max()
for ax, k, ti in ((axs[0], "fixed", "俯仰 130 至 170 度"), (axs[1], "mesh", "俯仰 80 至 200 度")):
    Z = np.ma.masked_equal(N[k], 0)
    h = ax.pcolormesh(X, Y, Z * 3, cmap=cm, vmin=-12, vmax=top * 3, shading="nearest")
    ax.add_patch(Polygon(np.array(PM.outline_polygon(cfg)) * 100, fc="#D5DCE7", ec="#8A97AB", zorder=3))
    ax.text(0, 2.0, "底座", ha="center", color="#5A6678", zorder=4)
    ax.set_aspect("equal"); ax.set_xlim(-35, 35); ax.set_ylim(-1, 35.5); ax.set_title(ti, fontsize=25, color=H(NAVY), pad=12); ax.tick_params(labelsize=21)
    ax.set_xlabel("左右（cm）", fontsize=22)
axs[0].set_ylabel("前方（cm）", fontsize=22)
cb = f.colorbar(h, ax=axs, fraction=.025, pad=.02); cb.set_label("可用俯仰角（度）", fontsize=22, labelpad=14); cb.ax.tick_params(labelsize=20); cb.ax.set_ylim(0, top * 3); cb.outline.set_visible(False)
save(f, "reach_map")
area = lambda k: float(((N[k] > 0) * (rs[:, None] * .005 * math.radians(4))).sum() * 1e4)
front = int(np.argmin(abs(az)))
nums["reach"] = {k: dict(area_cm2=round(area(k)), front_min_cm=round(float(rs[N[k][:, front] > 0].min()) * 100, 1),
                         front_max_cm=round(float(rs[N[k][:, front] > 0].max()) * 100, 1), pairs=int(N[k].sum())) for k in N}

# ---------------------------------------------------------------- 3 轮廓反算（实机画面）
from perception import scan as SC   # noqa: E402
import roi_pose as RP       # noqa: E402
from blocks_detector import BlocksDetector  # noqa: E402
det, best = BlocksDetector(), None
for run in sorted((ROOT / "data/runs/pipeline").glob("20261106_*")):
    try:
        sc = SC.Scan(run); sc.register(); ps = sc.camera_poses()
    except Exception as e:                      # noqa: BLE001  不完整的扫描跳过
        print("skip", run.name, e); continue
    for i, im_ in enumerate(sc.images):
        for dd in det.detect(im_, conf=.6):
            bb = dd["bbox"]
            if min(bb[0], bb[1], 640 - bb[2], 480 - bb[3]) < 25:
                continue
            fx_ = RP.solve_top_face(im_, bb, ps[i], sc.k, sc.dist)
            if fx_["ok"] and abs(fx_["yaw_deg"]) > 12:
                sco = fx_["score"] * fx_["support"] * fx_["box_iou"]
                if best is None or sco > best[0]:
                    best = (sco, i, dd, fx_, sc, ps, run.name)
_, vi, d, fix, scan, poses, run_name = best
im = RP.undistort_frame(scan.images[vi], scan.k, scan.dist)
c0 = RP._initial_centre(np.array(d["bbox"], float), poses[vi], scan.k, scan.dist)
hull = lambda x, y, yaw: cv2.convexHull(RP.cube_corners_uv(poses[vi], scan.k, x, y, math.radians(yaw)).astype(np.float32))[:, 0]
x0, y0, x1, y1 = d["bbox"]
m = 45
cx0, cy0, cx1, cy1 = max(0, int(x0 - m)), max(0, int(y0 - m)), min(640, int(x1 + m)), min(480, int(y1 + m))
f, axs = plt.subplots(1, 2, figsize=(12.6, 6.0))
for ax, ti in zip(axs, ("初值：射线与桌面求交", "结果：立方体轮廓对齐边缘")):
    ax.imshow(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)); ax.set_xlim(cx0, cx1); ax.set_ylim(cy1, cy0); ax.axis("off")
    ax.set_title(ti, fontsize=18, color=H(NAVY), pad=10)
axs[0].add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec="#FFD23F", lw=3))
axs[0].add_patch(Polygon(hull(c0[0], c0[1], 0), fill=False, ec="#FF5A3C", lw=3, ls="--"))
fx, fy = np.array(fix["map_cm"]) / 100
axs[1].add_patch(Polygon(hull(fx, fy, fix["yaw_deg"]), fill=False, ec="#20E070", lw=3.5))
axs[1].add_patch(Polygon(RP.top_face_uv(poses[vi], scan.k, fx, fy, math.radians(fix["yaw_deg"])), fill=False, ec="#20E070", lw=2, ls=":"))
save(f, "contour_fit")
nums["contour"] = dict(run=run_name, view=vi, det={k: d[k] for k in d if k != "bbox"}, fix=fix, start_cm=(c0 * 100).round(2).tolist())

# ---------------------------------------------------------------- 4 视差：手机俯拍时方块高度造成的偏移
cam = np.array([39.6, 43.8]); by = 5.0                         # 手机在地图坐标 (12.6, 39.6, 43.8) cm，取前后剖面
topc = np.array([by, 3.0]); g = cam + (topc - cam) * cam[1] / (cam[1] - topc[1])
f, ax = plt.subplots(figsize=(9.6, 5.6))
ax.axhline(0, color="#5A6678", lw=2)
ax.add_patch(Rectangle((by - 1.5, 0), 3, 3, fc=H(CYAN), ec="none"))
ax.plot(*zip(cam, g), color=H(RED), lw=2.2)
ax.plot(*cam, "s", ms=20, color=H(NAVY)); ax.text(cam[0] + 1.8, cam[1], "手机", va="center", fontsize=17, color=H(NAVY))
ax.plot([g[0]], [0], "o", ms=10, color=H(RED)); plt.rcParams["font.size"] = 20
ax.plot([g[0], by], [-2.2, -2.2], color=H(RED), lw=4)
ax.text((g[0] + by) / 2, -5.6, f"偏 {abs(g[0]-by):.1f} cm", ha="center", color=H(RED), fontsize=16)
ax.plot([by, by], [0, -2.6], color="#8A97AB", lw=1); ax.plot([g[0], g[0]], [0, -2.6], color="#8A97AB", lw=1)
ax.text(by + 3, 3.4, "方块高 3 cm", color="#1B2433")
ax.set_aspect("equal"); ax.set_xlim(-6, 48); ax.set_ylim(-8, 48); ax.axis("off")
save(f, "phone_parallax"); nums["parallax_cm"] = float(abs(g[0] - by))

# ---------------------------------------------------------------- 5 分层高度图：拿走上层之后
b1, b2 = S.Box("block", "b1", (0, .20, TABLE + .015), (.015,) * 3), S.Box("block", "b2", (0, .20, TABLE + .045), (.015,) * 3)
cmap = CollisionMap.from_boxes([b1, b2], TABLE, cell_m=.005, bounds_m=(-.035, .165, .035, .235))
top_h = cmap.height.copy(); lab = cmap.labels
single = np.where(lab == 2, 0, top_h); layered = np.where(lab == 2, cmap.under, top_h)
xs, ys = cmap.cell_centres()
f = plt.figure(figsize=(15.5, 5.2))
for i, (Z, ti) in enumerate(((top_h, "两层叠放的高度图"), (single, "单层：拿走上层，下层消失"), (layered, "分层：拿走上层，下层仍在"))):
    ax = f.add_subplot(1, 3, i + 1, projection="3d", computed_zorder=False)
    z = Z.ravel() * 100
    col = np.where(z > 4.5, H(ORANGE), np.where(z > 1, H(BLUE), "#E6EBF3"))
    ax.bar3d(xs.ravel() * 100 - .25, ys.ravel() * 100 - .25, 0, .5, .5, np.maximum(z, .02), color=col, shade=True, edgecolor="white", linewidth=.25)
    ax.set_zlim(0, 6.5); ax.set_box_aspect((1, 1, .9)); ax.view_init(24, -52); ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([0, 3, 6])
    ax.set_title(ti, fontsize=25, color=H(RED) if i == 1 else H(NAVY), y=.98)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.pane.set_facecolor("white"); a.pane.set_edgecolor("#D5DCE7"); a._axinfo["grid"]["color"] = "#E6EBF3"
f.text(.655, .5, "", ha="center")
f.subplots_adjust(wspace=.02, left=.01, right=.98)
save(f, "layered_height_map")
# ---------------------------------------------------------------- 6 层高假设在两类视角里的投影
import kinematics_views as KV                      # noqa: E402
from camera_model import ArmCamera                 # noqa: E402
_, vinfo = KV.items(0.02, 0.20)
kmat = scan.k; ac = ArmCamera()


def hyp(q4, lv):
    x, y = vinfo["levels"][lv]
    c = np.array([[x + i * .015, y + .0675 + j * .015, TABLE + .03 * lv + kk * .03] for i in (-1, 1) for j in (-1, 1) for kk in (0, 1)])
    M = np.linalg.inv(ac.base_T_cam(list(q4) + [92])); p = c @ M[:3, :3].T + M[:3, 3]
    uv = p @ kmat.T; uv = uv[:, :2] / uv[:, 2:]
    return cv2.convexHull(uv.astype(np.float32))[:, 0]


def split(q4):
    hs = [hyp(q4, lv) for lv in range(3)]
    cs, sz = [(h.min(0) + h.max(0)) / 2 for h in hs], np.mean([np.ptp(h, 0).mean() for h in hs])
    return min(np.linalg.norm(cs[0] - cs[1]), np.linalg.norm(cs[1] - cs[2])) / sz, hs


inside = lambda hs: all((h.min() >= 0 and h[:, 0].max() <= 640 and h[:, 1].max() <= 480) for h in hs)
import field_scan as FS                            # noqa: E402
old = [(split(q[:4]), q) for q in FS.SCAN_POSES]; new = [(split(n["pose"]), n["pose"]) for n in vinfo["new"]]
nums["hyp"] = dict(old=[[round(float(a[0]), 3), inside(a[1])] for a, _ in old], new=[[round(float(a[0]), 3), inside(a[1])] for a, _ in new])
pick = [max([o for o in old if inside(o[0][1])] or old, key=lambda o: o[0][0]), max(new, key=lambda o: o[0][0])]
f, axs = plt.subplots(1, 2, figsize=(13, 5.4))
for ax, ((gain, hs), qv), ti in zip(axs, pick, ("现有视角（完整入画的一个）", "计算选出的测高视角")):
    for lv, (h, col) in enumerate(zip(hs, (RED, ORANGE, CYAN))):
        ax.add_patch(Polygon(h, fc=H(col), alpha=.22, ec="none")); ax.add_patch(Polygon(h, fill=False, ec=H(col), lw=3, label=f"假设在第 {lv+1} 层"))
    ax.add_patch(Rectangle((0, 0), 640, 480, fill=False, ec="#8A97AB", lw=1.5))
    ax.set_xlim(-5, 645); ax.set_ylim(485, -5); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(f"{ti}\n相邻层假设错开 {gain:.2f} 个块宽", fontsize=17, color=H(NAVY), pad=10)
f.legend(*axs[1].get_legend_handles_labels(), loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(.5, -.04))
save(f, "height_hypotheses")
print(json.dumps(nums, default=dump, ensure_ascii=False, indent=1))
