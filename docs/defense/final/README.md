# 结题答辩配图与素材

2026-12-25 结题答辩。这里存可以在文档里复用的配图、出图脚本和幻灯片源文件；`结题答辩.pptx` 按 `.gitignore` 不入库。

引用示例（路径按所在文档调整）：

```markdown
![整臂碰撞点云](../defense/final/figures/arm_cloud.png)
```

## 配图（`figures/`）

“来源”区分实机画面和计算、仿真结果：后者只说明模型与计算自洽，不能当作实机结论。

### 目标定位

| 文件 | 内容 | 来源 |
|---|---|---|
| `phone_global_view.jpg` | 手机俯拍的机械臂与桌面全局，仅早期核对误差时使用 | 实机照片 |
| `phone_parallax.png` | 手机斜看时 3 cm 高的方块产生的视差 | 计算示意 |
| `contour_fit.png`、`contour_fit_plain.png` | 虚拟方块对齐前后（黄：检测框，红：初始位置，绿：对齐后）；后者不带标题 | 实机画面叠加计算结果 |
| `virtual_cube.jpg` | 虚拟方块对齐后的单块特写 | 实机画面叠加计算结果 |
| `scan_views.png` | 扫描视角（蓝）与测高视角（橙） | 渲染 |

### 建模、抓取与路径规划

| 文件 | 内容 | 来源 |
|---|---|---|
| `arm_old.png` | 旧的固定连杆模型 | 渲染 |
| `arm_cloud.png`、`arm_mesh.png` | 同一抓取姿态的整臂碰撞点云、三维网格 | 渲染 |
| `gripper_fourbar.png` | 平行四连杆夹爪张开与夹住 | 渲染 |
| `ik_geometry.png` | 由抓取点反算关节角的几何关系 | 计算 |
| `reach_map.png` | 可抓取范围：俯仰 130–170° 与 80–200° 对比 | 计算 |
| `route_astar.png` | 绕障路径（红：直接走，绿：A*） | 计算与渲染 |

### 多层叠放

| 文件 | 内容 | 来源 |
|---|---|---|
| `map_flat.png`、`map_height.png`、`map_layered.png` | 平面地图、高度地图、分层地图 | 计算 |
| `layered_height_map.png` | 拿走上层后，单层与分层高度图的差别 | 计算 |
| `height_hypotheses.png` | 方块在第 1–3 层的投影假设 | 仿真 |
| `stack_frames.png` | 夹爪与方块的坐标系 | 渲染 |
| `stack_place.png` | 三层叠放的放置位姿；三层只在仿真完成 | 仿真 |
| `stack_two_layers.jpg` | 两层叠放完成后的画面 | 实机照片 |

### 功能展示

| 文件 | 内容 | 来源 |
|---|---|---|
| `fn_web.png` | 网页作业台（日志回放时的截图） | 裁自中期 `app_web_v1_overview_20261106.png` |
| `fn_map.png` | A4 二维码地图局部 | 裁自中期 `map_a4_v4.png` |
| `fn_bin.png` | 腕部相机看到的亚克力桶 | 实机，裁自中期 `bin_real_20261106.png` |
| `sim_arm_scene.jpg` | 仿真三维场景 | 仿真 |
| `overview.jpg` | 主要配图的带编号总览 | 拼图 |

识别框画面等其余配图在[中期配图目录](../midterm/figures/)。

## 重新出图（`render/`）

各脚本开头写有用法和依赖。

| 脚本 | 生成 |
|---|---|
| `scenes.py`、`old_model.py` → `render_blender.py` | 三维渲染图：前两个写场景 JSON，后一个用 Blender 渲染 |
| `charts.py` | 二维结果图 |
| `map_upgrade.py` | 三张地图对比 |
| `overview.py` | `overview.jpg` |
| `common.py`、`kinematics_views.py` | 供上面脚本引用 |

脚本直接引用 `app/src` 和 `dev/sim` 的代码，按答辩时的代码写成，之后模块搬动时可能要改导入路径。

## 其他

- `build_ppt.js`：幻灯片源文件，每页备注里有讲稿。需要 npm 包 `pptxgenjs` 和 `jszip`。
- `assets/`：北京交通大学“项目答辩”模板的封面、内容页底图和校徽，版权归学校，仅用于答辩材料。
