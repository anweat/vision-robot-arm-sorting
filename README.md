# 基于计算机视觉的智能机械臂垃圾分拣与管理系统

只用**腕部单目相机**完成「看 → 算 → 抓 → 记」：扫描桌面、识别四类垃圾、算出位置与朝向、抓取并分类投放，每次动作落盘为事件记录。硬件为 Atlas 200I DK A2（昇腾 310B NPU）+ Dofbot 六舵机机械臂。

北京交通大学软件学院《软件开发与测试综合实训》课程项目，2026 秋季学期。

## 目录

| 章节 | 内容 |
|---|---|
| [当前状态](#当前状态) | 各功能做到哪、依据在哪 |
| [人员分工](#人员分工) | 四人负责的内容与代码位置 |
| [仓库结构](#仓库结构) | 各目录是什么 |
| [已有工作索引](#已有工作索引) | 按“想做什么”找代码和文档；不在仓库里的东西、取回模型与贴面 |
| [文档入口](#文档入口) | 需求、实测、任务记录等主要文档 |
| [快速开始](#快速开始) | 准备、离线测试、仿真、实机 |
| [遥控与几何预演](#遥控与几何预演)、[仿真后端](#仿真后端给前端联调) | 遥控页与仿真的说明 |
| [开发入口](#开发入口)、[原始资料](#原始资料) | 文档索引、官方资料与文件清单 |

## 当前状态

结题提交版本，2026-12-26。`main` 与集成分支 `dual/host-board` 是同一份代码。

| 功能 | 状态 | 依据 |
|---|---|---|
| 视觉识别 | 实机，板上 NPU | 自训四类模型 mAP@0.5 **0.952**，**12.9 ms/帧** |
| 分拣入桶 | 实机可用，整轮还不稳定 | 旧流水线最好一轮 **4/4**、99 秒；现行分步流程 2026-12-22 单块投放成功，[整轮 4 次均未通过](records/hardware-tests/2026-12-22-board4/README.md) |
| 多层叠放 | 实机两层、三层均已完成 | 两层见[板4 记录](records/hardware-tests/2026-12-22-board4/README.md)；三层 `stack3` 于 2026-12-23 实机叠成 4 次（见提交 `2e00323` 与演示视频），此后改过避让规则，改后只做过空跑 |
| 网页 | 网关 + 网页，板上可用 | 作业、手动操作、流程脚本、历史、定时与报警；手动控制经硬件服务的[实机记录](records/hardware-tests/2026-12-23-web-hardware-manual/README.md) |
| 手势、语音 | 已上板 | [手势现场采样](records/hardware-tests/2026-12-22-gesture-field/README.md)；语音见[硬件实测](docs/current/05-板卡连接与硬件实测.md) |
| 手机 App | 跳板已上板，双摇杆只做过仿真联调 | [App 说明](app/mobile/android/README.md) |
| 离线测试 | **703 项**：0 失败、0 错误、8 项跳过 | 2026-12-26，Mac，全新克隆；`app/tests` 572 项 + `dev/tests` 131 项 |

## 人员分工

四人工作量各占 25%。代码一栏列的是主要位置。

| 成员 | 方向 | 负责内容 | 主要代码与材料 |
|---|---|---|---|
| 赵杰雄 | 硬件组：感知与执行 | 检测模型与板上推理；多视角定位与路径解算；整臂建模、多层叠放、仿真；流程编排与系统集成 | `app/src/` 的 `vision/`、`perception/`、`spatial/`、`planning/`、`solve/`、`flow/`；`dev/sim/`、`dev/vision/` |
| 张浩然 | 硬件组：外设与交互 | 垃圾桶制作与标定；灯光蜂鸣、堵转保护；手势交互与预设动作；上板部署与实机调参 | `materials/bins/`、`app/src/interact/`、`app/config/flows/`、`app/scripts/` |
| 刘子怡 | 前端组：电脑端前端 | 板载网关与对外服务；控制面板与三维视图；流程脚本编辑；定时启动与告警页 | `app/src/web/` |
| 王敏毓 | 前端组：手机端与数据 | 手机 App 与双摇杆；分拣记录与统计；数据导出；前端测试与日志回放 | `app/mobile/android/`、`app/src/tools/log_contract.py`、`app/src/web/` |

## 仓库结构

| 目录 | 是什么 |
|---|---|
| [`app/`](app/README.md) | **板卡应用完整版本**：控制台、板载网关、相机服务、分步流程、规划与几何、网页前端、手机 App、上板脚本、配置、日志契约、应用测试。布局与板上 `/root/arm-app` 相同，单独拷走即可部署 |
| `dev/` | 开发侧，引用 `app/src/`：仿真后端 `sim/`、离线分析与制图 `tools/`、标定与数据集 `spatial/` `vision/` `pipeline/`、未接入的实验 `tasks/`、资料盘点/Blender/NPU 与硬件诊断脚本 `scripts/`（[索引](dev/scripts/README.md)）、这些代码的测试 `tests/` |
| [`docs/`](docs/README.md) | `current/` 现行文档、`archive/` 按阶段归档的过程文档、`decisions/` 设计决定 |
| [`records/`](records/README.md) | 入库的实测与实验原始结果（板上测试 JSON、离线实验、资料盘点、回放视频） |
| [`materials/`](materials/README.md) | 做实物用的资料：地图 PDF、标定板、桶的 DXF/PDF/贴纸、物块照片 |
| `archive/` | 被替代的旧实现、旧配置、旧 worktree 快照，不再维护 |
| `data/`、`资料/` | 不入库：本机运行数据（历史会话在 `data/archive/`）、原始与第三方资料 |

每次搬动的明细见 [34 仓库结构与应用版本](docs/current/34-仓库结构与应用版本.md)；中期后的任务与上手方式见 [37 中期后任务清单](docs/current/37-中期后任务清单.md)、[38 中期后开发指南](docs/current/38-中期后开发指南.md)。

> 本仓库区分三种状态：**文件存在**、**官方示例描述可运行**、**本机实测通过**。所有性能与硬件结论都附日期、设备、版本、条件和证据。

## 已有工作索引

按“想做什么”找入口。状态一栏区分**实机实测**、**仅离线/仿真验证**和**设计值**。

| 想做什么 | 代码 | 文档 | 状态 |
|---|---|---|---|
| 看懂整个项目做什么、不做什么、怎么验收 | — | [需求规格](docs/current/10-需求规格.md) | 2026-10-09 需求审查用 |
| 更精确的物块中心/夹取角（不换模型） | `app/src/vision/roi_pose.py`（已接入定位）；`dev/tasks/grip_solver.py`（离线，未接入） | [ROI 棱边解算与腕部角度审计](docs/current/28-ROI棱边解算与腕部角度审计.md) | 合成/离线验证，实机未测 |
| 看任务完成情况与遗留项 | — | [剩余整理任务与分工](docs/current/55-剩余整理任务与分工.md)（更早的见 [37](docs/current/37-中期后任务清单.md)） | 2026-12-26 |
| 开发前端或手机端 | `app/src/web/`（网关与网页）、`app/mobile/android/`；`dev/sim/`（仿真后端，三维视图用课程 STL 网格） | [接口文档](docs/current/15-接口文档.md)、[仿真模块](docs/current/16-仿真模块.md)、[32](docs/current/32-操作逻辑简化与分步任务.md)、[34](docs/current/34-仓库结构与应用版本.md) | 仿真联调；网关与跳板已上板 |
| 做日志页、统计页、导出 | `app/src/tools/log_contract.py`；`app/samples/`（实机与仿真日志样例） | [日志契约](docs/current/18-日志契约.md) | 契约 v1；实机样例 0 处不符 |
| 遥控机械臂、采样、标定 | `app/src/teleop/`、`app/src/adapters/safe_arm.py` | [遥控与场景标定工作台](docs/archive/stage1-research/08-遥控与场景标定工作台.md) | 实机实测 |
| 自动分拣、叠放一轮 | `app/src/flow/`（编排与步骤）、`app/config/flows/*.yaml`（流程脚本） | [流程脚本](docs/current/35-流程脚本与前端整理.md)、[两侧结构和接口](docs/current/54-主机与板卡两侧结构和接口设计.md) | 实机：单块与两层成功，整轮不稳定 |
| 看旧流水线 | `archive/legacy_pipeline/` | [探索记录](docs/archive/stage1-research/11-探索记录.md) | 已归档；实机累计 18/22 块 |
| 识别四类物块 | `app/src/vision/blocks_detector.py`；训练与合成 `dev/vision/train_blocks.py`、`synth_blocks.py` | [物块与贴纸类别](docs/current/07-物块与贴纸类别.md)、[资产清单](docs/archive/stage2-midterm/09-资产清单.md) | 实机实测，板上 NPU |
| 正逆解、相机位姿、地图定位 | `app/src/spatial/` | [硬件实测](docs/current/05-板卡连接与硬件实测.md) 2026-09-25 触点标定与手眼 | 实机实测 |
| 限位、禁入区、夹爪判定 | `app/config/arm_limits.json`、`app/src/spatial/workspace.py` | [硬件实测](docs/current/05-板卡连接与硬件实测.md) | 实机实测 |
| 打印地图、做垃圾桶 | `dev/tools/make_map.py`、`make_bins.py`；`materials/maps/`、`materials/bins/` | [实体容器选型约束](docs/archive/stage1-research/12-实体容器选型约束.md) | 地图 v2 实机在用；v3、v4（窄桌）与桶为设计值；桶打版包见 `materials/bins/README.md`；窄桌双桶方案与联调清单见 [24](docs/current/24-垃圾桶建模与仿真联调.md) |
| 复盘一次运行 | `dev/tools/analyze_session.py`、`run_stats.py` | — | 离线 |
| 查官方资料与上游源码 | `资料/`（不入库） | [官方源码导入审计](docs/current/06-官方源码导入审计.md)、[官方案例与调研](docs/archive/stage1-research/03-官方案例与调研.md) | 归档 |

### 不在仓库里的东西

`data/` 和 `资料/` 整个目录不入库（`.gitignore`），仓库不用 LFS。克隆下来的人**没有**下面这些；前两项挂在 Release 上，其余要从持有的机器另行拷贝：

| 缺什么 | 放在哪 | 从哪拿 | 没有它会怎样 |
|---|---|---|---|
| 四类检测模型 v3（`best.onnx`、`best.pt`、`blocks4_yolov8n.om`） | `data/models/blocks4/v3/` | Release `assets-v4` 的 `blocks4_v3_models.zip`（22 MB） | 自动分拣和仿真里的检测对照不可用；仿真的画面与控制不受影响 |
| 物块 20 张贴面 | `data/reference/block_faces/` | Release `assets-v4` 的 `block_faces.zip`（0.6 MB） | **仿真后端无法启动**，`dev/tests/test_sim.py` 全部跳过 |
| 语音识别模型（WeNet 编码器，Atlas 200I DK A2） | `data/models/wenet_asr/` | Release `assets-v4` 的 `asr_wenet_offline_encoder.zip`（65 MB） | E7 语音控制不能用；其余功能不受影响 |
| 手势识别模型（HRNet 四分类，Atlas 200I DK A2） | `data/models/gesture_hrnet/` | Release `assets-v4` 的 `gesture_hrnet_4cls.zip`（103 MB） | E1 手势交互不能用；其余功能不受影响 |
| 数据集、扫描画面、采集画面 | `data/datasets/`、`data/runs/`、`data/captures/` | 另行拷贝 | 不能重训。事件日志的样例已入库（`app/samples/`） |
| 官方三类模型、课程包、`Arm_Lib` 源码、上游 ROS 2 工程 | `data/models/official_arm/`、`资料/` | 约 2.7 GB | 第三方内容，按[资产清单](docs/archive/stage2-midterm/09-资产清单.md)里的链接自行下载 |

**例外（2026-11-20 起入库，克隆即能跑仿真）**：下面三样另有一份放在仓库里，代码优先读本机 `data/` 里的，没有才读入库的：

| 内容 | 入库位置 | 本机 `data/` 位置（优先） |
|---|---|---|
| 四类检测模型 v3 的 `best.onnx`、板上用的 `blocks4_yolov8n.om`（共 19 MB；训练用的 `best.pt` 不入库） | `app/assets/models/blocks4/v3/`（随 `app/` 一起部署到板上） | `data/models/blocks4/v3/` |
| 物块 20 张贴面（0.6 MB） | `dev/sim/assets/block_faces/` | `data/reference/block_faces/` |
| 仿真三维的机械臂网格（课程 STL 抽稀，0.3 MB） | `dev/sim/assets/web_meshes.json` | `data/sim/web_meshes.json`（有 `资料/` 时用 `dev/sim/web_meshes.py` 重新生成） |

所以上表前两行现在只在重训、或想用本机另一版模型时才需要从 Release 取。换模型时发新的 Release，**同时**更新入库的副本。

**Windows 一键跑仿真**：克隆后双击 `dev\sim\start_windows.cmd`（要有带 uv 的 Python；没有就 `python -m pip install uv`）。它会修好下面说的 `app\data`、找到装了 uv 的 Python、开三个窗口（仿真控制台 8771、仿真硬件服务 8772、网关 8093），等仿真起来后打开 <http://127.0.0.1:8093/>；关掉这些窗口即停止。首次运行 uv 要下载 opencv / numpy / onnxruntime（约 70 MB）。2026-11-20 在 Windows（Anaconda Python 3.14 + uv 0.13）上从干净克隆跑通，网页上的「夹爪自检」脚本整轮完成。

手动处理时注意：`app/data` 在仓库里是指向 `../data` 的符号链接，Windows 默认把它检出成一个写着 `../data` 的小文本文件，网关的日志、流程会话会写不进去。在仓库根目录执行：

```bat
del app\data && mklink /J app\data data && git update-index --skip-worktree app/data
```

### 取回模型与贴面

检测模型和贴面的包，路径从仓库根目录算起，在根目录解压即可；语音和手势的包要解压到 `data/models/` 并改成代码读取的目录名。[Release 页面](https://github.com/anweat/vision-robot-arm-sorting/releases/tag/assets-v4)上可以直接点下载，或者：

```sh
gh release download assets-v4 -R anweat/vision-robot-arm-sorting -D /tmp/arm-assets
```

```sh
cd /tmp/arm-assets && shasum -a 256 -c SHA256SUMS.txt
```

```sh
unzip -o /tmp/arm-assets/blocks4_v3_models.zip -d . && unzip -o /tmp/arm-assets/block_faces.zip -d .
mkdir -p data/models
unzip -o /tmp/arm-assets/asr_wenet_offline_encoder.zip -d data/models && mv data/models/asr_wenet_offline_encoder data/models/wenet_asr
unzip -o /tmp/arm-assets/gesture_hrnet_4cls.zip -d data/models && mv data/models/gesture_hrnet_4cls data/models/gesture_hrnet
```

解压命令都在仓库根目录执行。完成后 `dev/tests/test_sim.py` 不再跳过，仿真后端可以启动。

两个新模型的**可用性已于 2026-10-16 上板验证**：语音 10 轮识别文本一致（推理中位 121.0 ms）、手势输出 `[1,4]` 且与 ONNX argmax 一致（中位 9.07 ms）。**识别率与端到端时延仍未测**；来源与芯片核对见[语音与手势模型调研](docs/archive/stage2-midterm/19-语音与手势模型调研.md)，实测条件与原始数据见[硬件实测](docs/current/05-板卡连接与硬件实测.md)。`assets-v3` 仍然保留，只含前两项资产。

- 只做前端联调：两个包都要（贴面必需；没有模型时“检测对照”一栏报不可用，其余正常）。
- 上板跑分拣：用包里的 `blocks4_yolov8n.om`（`Ascend310B1`）；`best.onnx` 用于 Mac 等其他机器。
- 模型是 v3：2026-09-26 训练，136 张真实图 + 800 张合成图，验证集 mAP@0.5 0.952；训练细节见[资产清单](docs/archive/stage2-midterm/09-资产清单.md)。换了模型要发新的 Release 并改这里的标签名，不要覆盖旧包。
- 权重由 Ultralytics YOLOv8n（AGPL-3.0）训练得到；贴面是本组实物物块的照片，贴纸图案来自课程套件。两者只为本课程项目使用。

## 文档入口

- **[需求规格](docs/current/10-需求规格.md)** — 按课程需求审查五项：做什么 / 不做什么 / 验收指标 / 接口契约 / 已知风险
- **[探索记录](docs/archive/stage1-research/11-探索记录.md)** — 这段开发做了什么、为什么那样做、哪些判断被实测推翻（配图）；[讲解与展示用的在线版](https://claude.ai/code/artifact/76dbd50f-7f45-4ba0-a161-8ab46088fbe2)
- **[资产清单](docs/archive/stage2-midterm/09-资产清单.md)**（2026-10-11，已归档）— 代码、模型、数据集、标定、实测记录与公开来源
- **[硬件实测](docs/current/05-板卡连接与硬件实测.md)** — 全部实机结论，按日期倒序
- **[现行文档总览](docs/current/README.md)** — 现在有效的全部文档，按主题分组
- **[中期后任务清单](docs/current/37-中期后任务清单.md)**、**[中期后开发指南](docs/current/38-中期后开发指南.md)** — 接下来做什么、怎么上手
- **[剩余整理任务与分工](docs/current/55-剩余整理任务与分工.md)** — 每项任务的完成记录、证据与遗留问题

## 快速开始

三种运行方式：离线测试和仿真只要一台电脑，实机要有开发板和机械臂。

### 1. 准备

需要 Git、Python 3.12 和 [uv](https://docs.astral.sh/uv/)（没有就 `python3 -m pip install uv`）。依赖由 uv 在首次运行时下载，约 70 MB。检测模型、物块贴面和机械臂网格已在仓库里，测试和仿真不用另外下载。

`data/` 不入库，克隆后先在仓库根目录建一个空的（`app/data` 是指向它的符号链接）：

```sh
mkdir -p data
```

Windows 上符号链接要另外处理，用下面的一键脚本即可，它会自动修好。

### 2. 离线测试

```sh
uv run --no-project --python 3.12 --with 'opencv-python<5' --with numpy --with onnxruntime --with pyyaml python app/run_offline_tests.py
```

约 2 分钟，最后一行应是 `ran=703 fail=0 err=0 skip=8`。跳过的是缺本机模型或录制数据的用例。中途打印的 `ConnectionResetError` 是用例主动断开连接造成的，不算失败。

### 3. 仿真（不需要硬件）

Mac / Linux：

```sh
DEVICE=1 sh dev/sim/start_local.sh
```

启动后打开网页 <http://127.0.0.1:8093/>，点「开始」会在仿真里跑一轮分拣；仿真三维视图在 <http://127.0.0.1:8771/sim/>。`DEVICE=1` 会同时启动仿真的硬件服务（:8772），不加它「开始」不可用。停止：

```sh
sh dev/sim/start_local.sh stop
```

Windows：双击 `dev\sim\start_windows.cmd`，关掉它开的窗口即停止。

随机摆放的物块有些够不着或离桶太近，规划器会跳过并在日志里写明原因，所以一轮不一定放完全部物块。仿真只说明几何与接口自洽，不代表实机精度。细节见[仿真模块](docs/current/16-仿真模块.md)。

### 4. 实机（Atlas 200I DK A2 + Dofbot）

**任何动作前先读[硬件安全边界](docs/current/05-板卡连接与硬件实测.md)，并人工确认设备周围安全。** 「停止」不是急停。

电脑用网线直连板卡（`root@192.168.137.100`），在仓库根目录部署：

```sh
app/scripts/deploy.sh
```

在板上启动硬件服务和网关，再做只读自检：

```sh
sh /root/arm-app/scripts/board_up.sh flow
```

```sh
python3 /root/arm-app/scripts/board_check.py
```

浏览器打开 `http://<板卡 IP>:8090/`，口令在板上的 `/root/arm-app/data/gateway_token`。启动服务不会让机械臂动，点「开始」或运行脚本才会动。

- 流程脚本在 `app/config/flows/`：`sort` 分拣入桶、`stack` 叠放、`stack3` 叠三层（要先拿走两个桶）、`dance` 预设动作。
- 语音和手势要另取两个模型，见[取回模型与贴面](#取回模型与贴面)。
- 手机跳板、链路检查和常见故障见[启动与链路检测指南](docs/current/36-启动与链路检测指南.md)。

## 遥控与几何预演

控制台自带的遥控页（**维护模式**：只做调试兜底，新功能加在网关网页 `app/src/web/`）：`python3 app/src/teleop/server.py`，打开 <http://127.0.0.1:8765/>。默认离线模拟，支持关节点动、腕部相机视锥、场景物块、冻结帧平面标定与采样。

[使用说明、当前记录索引和实机边界](docs/archive/stage1-research/08-遥控与场景标定工作台.md)。本次只完成离线验证，未执行实机动作。

## 仿真后端（给前端联调）

启动方式见[快速开始](#3-仿真不需要硬件)。`dev/sim/` 是独立模块：与实机控制台同一套 `/api/*`（同一个 `Controller`），并用 `device_server.py` 提供与板上相同的 `/api/v1`，外加合成的腕部相机画面、可抓放的物块、可更换的地图和垃圾桶。不导入 `Arm_Lib`，不可能驱动实机。

[接口、参数来源、未建模的部分和评估结果](docs/current/16-仿真模块.md)。

## 开发入口

- [文档索引](docs/README.md)
- 早期资料盘点（2026-09，已归档）：[软硬件资源](docs/archive/stage0-course-inventory/01-软硬件资源.md)、[现有代码与接口](docs/archive/stage0-course-inventory/02-代码与接口.md)、[空间定位与组合任务方案](docs/archive/stage0-course-inventory/03-空间定位与任务组合.md)、[摄像头与机械臂模块审计](docs/archive/stage0-course-inventory/04-摄像头识别与机械臂模块审计.md)
- [板卡连接与硬件实测](docs/current/05-板卡连接与硬件实测.md)
- 官方指南与机械臂依赖归档：`资料/官方资料/Atlas-200I-DK-A2-机械臂/README.md`（不入库，只在本机）
- [官方 ROS 2 工程固定源码与导入审计](docs/current/06-官方源码导入审计.md)
- [全部文件清单](records/inventory/全部资源.csv)

## 原始资料

- [资料归档导航](README-资料导航.md)
- 第二阶段离线图文说明：`资料/课程说明/第二阶段-机械臂基础控制/index.html`（不入库，只在本机）

原始资料保持原样。运行 `python dev/scripts/inventory_resources.py` 可重新生成清单，不执行模型或机械臂动作。不要直接批量执行课程片段或 Notebook：其中包含顶层运动指令。实机限位按指定的第二阶段课程说明执行，测试状态与未通过项见硬件实测文档。
