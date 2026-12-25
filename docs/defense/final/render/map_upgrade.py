"""叠放页配图：平面地图、高度地图、分层地图（数据由项目的 CollisionMap 生成）。
用法：uv run --with numpy --with matplotlib --with 'opencv-python<5' python map_upgrade.py"""
from common import *   # noqa: F401,F403
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from planning import scene as S
from planning.collision_map import CollisionMap

plt.rcParams["font.family"] = ["Hiragino Sans GB"]
H = lambda c: "#" + c
FREE = "#E6EBF3"
half = (.015,) * 3
b1 = S.Box("block", "b1", (0, .20, TABLE + .015), half)
b2 = S.Box("block", "b2", (0, .20, TABLE + .045), half)
m = CollisionMap.from_boxes([b1, b2], TABLE, cell_m=.005, bounds_m=(-.035, .165, .035, .235))
xs, ys = (v.ravel() * 100 - .25 for v in m.cell_centres())
top, under = m.height.ravel() * 100, m.under.ravel() * 100
on = top > 1


def panel(i, draw):
    ax = f.add_subplot(1, 3, i + 1, projection="3d", computed_zorder=False)
    ax.bar3d(xs, ys, 0, .5, .5, .02, color=np.where(on & (i == 0), H(BLUE), FREE), shade=False, edgecolor="white", linewidth=.25)
    draw(ax)
    ax.set_zlim(0, 6.5); ax.set_box_aspect((1, 1, .9)); ax.view_init(24, -52)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([0, 3, 6]); ax.tick_params(axis="z", labelsize=20)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.pane.set_facecolor("white"); a.pane.set_edgecolor("#D5DCE7"); a._axinfo["grid"]["color"] = FREE


bars = lambda ax, z0, dz, c: ax.bar3d(xs[on], ys[on], z0, .5, .5, dz, color=H(c), shade=True, edgecolor="white", linewidth=.25)
f = plt.figure(figsize=(15.5, 4.8))
panel(0, lambda ax: None)
panel(1, lambda ax: bars(ax, 0, top[on], ORANGE))
panel(2, lambda ax: (bars(ax, 0, under[on], BLUE), bars(ax, under[on], top[on] - under[on], ORANGE)))
f.subplots_adjust(wspace=.0, left=0, right=1, bottom=0, top=1)
for i, n in enumerate(("map_flat", "map_height", "map_layered")):
    w = 15.5 / 3
    f.savefig(FIGS / f"{n}.png", dpi=160, transparent=True, bbox_inches=matplotlib.transforms.Bbox([[i * w, 0], [(i + 1) * w, 4.8]]))
