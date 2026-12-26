# app — 板卡应用完整版本

更新：2026-12-26。这里是**部署到板上的全部东西**，加上网页前端和手机 App。目录布局和板上的 `/root/arm-app` 完全相同（`app/src/…` 在板上就是 `/root/arm-app/src/…`），整个目录单独拷走就能部署和运行，不依赖仓库里的其他目录。

仓库其他部分：`dev/` 是仿真后端、离线分析工具和实验脚本，会引用这里的模块；`docs/` 是文档；`archive/` 放已被替代的旧实现。旧流水线（原 `src/pipeline/`、`src/tasks/console_grasp.py` 等）从 2026-12-11 起整体在 `archive/legacy_pipeline/`，只用于读旧日志和重跑旧录像。结构和归档清单见 [34-仓库结构与应用版本](../docs/current/34-仓库结构与应用版本.md)。

## 组成

| 部分 | 位置 | 在哪运行 | 作用 |
|---|---|---|---|
| 相机服务 | `src/adapters/board_camera_server.py` | 板上 :8080（仅本机） | `/dev/video0` 的唯一持有者，给出带采集时间的帧 |
| 硬件服务 | `src/hardware/server.py` | 板上 127.0.0.1:8766 | 动臂的唯一一侧：`/api/v1`（state、motion/run、gripper、frame），限位、禁入区、分段回读、速度、触地探测（[54](../docs/current/54-主机与板卡两侧结构和接口设计.md)） |
| 控制台（只剩页面） | `src/teleop/server.py --hardware --execute` | 板上 127.0.0.1:8765 | 摇杆遥控页、地图显示和操作权；动作经硬件服务，不能与硬件服务同时持有舵机 |
| 板载网关 | `src/web/serve.py --lan --port 8090` | 板上 :8090 | 对外唯一入口：口令、多端、SSE 推送、日志与统计、定时、任务、报警。「开始」跑分步流程（`config/flows/sort.yaml` → `src/flow/orchestrator.py --hardware … --really`）；旧流水线的 `--task` 入口已随归档去掉 |
| 网页前端 | `src/web/index.html`、`src/web/js/` | 由网关托管 | 作业/控制/任务/历史/定时页，无构建的 ES Module |
| 分步流程（默认） | `src/flow/`（编排器、步骤、observe/execute）、`config/flows/*.yaml` | 板上，网关拉起或单步 | 扫描→定位→建图→规划→执行→核对；实机联调未完成前速度按 [44](../docs/current/44-实机测试与调参清单.md) 低档 |
| 计算（入口 `src/solve/`） | `src/perception/`、`src/planning/`、`src/spatial/`、`src/vision/` | 板上 | 碰撞地图、A\*、四连杆夹爪、整臂网格碰撞、正逆解、地图定位、检测 |
| 操作员任务 | `src/tasks/`：`touch_survey`、`gripper_probe` | 板上，经硬件服务 | 触地标定、夹爪慢合探测；抓放/分拣/打乱/桶核对的旧工具在 `archive/legacy_pipeline/tasks/` |
| 语音/手势指令 | `src/interact/intents.py` | 仿真已接；实机未接 | 识别结果→指令的判定（[25](../docs/current/25-语音手势接口.md)） |
| 手机 App | `mobile/android/` | 安卓手机 | 跳板（Tailscale 转发网关与 SSH）+ 双摇杆控制 + 任务页（[说明](mobile/android/README.md)） |
| 上板脚本 | `scripts/hardware_up.sh`、`scripts/board_up.sh`、`scripts/board_beacon.py`、`scripts/board_check.py`、`scripts/deploy.sh` | 板上 / Mac | 起停硬件服务、旧控制台与网关（硬件服务和旧控制台不能同时运行）、局域网广播板卡地址、板卡自检（只读）、从 Mac 部署；整条链路检查用仓库的 `dev/tools/check_links.py`（[36](../docs/current/36-启动与链路检测指南.md)） |
| 配置 | `config/` | — | 限位、地图、桶、夹爪与连杆模型、标定、规划参数、流程脚本 |
| 接口契约与样例 | `contracts/log_event.schema.json`、`samples/` | — | 日志契约的 JSON Schema（由 `src/tools/log_contract.py` 生成）；回放与测试用的日志样例 |
| 测试 | `tests/` | Mac | 只测这里的代码，不需要硬件 |

`data/` 不入库：板上是真实目录（模型、运行记录、网关口令 `data/gateway_token`）；在 Mac 上 `app/data` 是指向仓库根 `data/` 的软链接。

## 部署与启动

```sh
# Mac：网线直连（root@192.168.137.100）
app/scripts/deploy.sh
# Mac：经手机跳板（31 §2.1），再重启三项服务
BOARD_HOST=root@<手机 Tailscale IP> BOARD_PORT=2222 app/scripts/deploy.sh --restart
```

```sh
# 板上（/root/arm-app）：旧控制台 + 网关，可重复执行；stop 停掉
sh scripts/board_up.sh
# 用分步流程时：硬件服务（/api/v1）取代旧控制台持有舵机，二选一，不能同时跑
sh scripts/hardware_up.sh
```

启动服务**不会让机械臂动**：硬件服务只读舵机，直到某个客户端发出第一条运动指令时才取得操作权。任何动作前先看[硬件安全边界](../docs/current/05-板卡连接与硬件实测.md)，并人工确认设备周围安全。“停止”不是急停：`Arm_Action_Mode(0)` 未经验证。

## 测试

```sh
uv run --with 'opencv-python<5' --with numpy --with onnxruntime --with pyyaml python -m unittest discover -s app/tests
```

2026-12-26，Mac，全新克隆（先 `mkdir -p data`）：`app/run_offline_tests.py` 一条命令跑两套，`ran=698 fail=0 err=0 skip=8`（`app/tests` 567、`dev/tests` 131；跳过的是需要板上环境的项）。旧流水线的 81 项测试已随代码归档在仓库 `archive/legacy_pipeline/tests/`，不在默认两套里。

## 状态（区分仿真与实机）

| 部分 | 实机 | 仿真 |
|---|---|---|
| 控制台运动接口（一套限位、隐式操作权、速度、`goto`、`drive`） | 板上在用（2026-11-18 触地标定经它驱动） | 经网关整轮联调 |
| 细步触地、精确回读 | 2026-11-18 实测（[33](../docs/current/33-触地标定与精确回读.md)） | 舵机模型对比 |
| 网关上板、手机跳板 | 2026-11-18 经跳板 SSH 上板；网关在板上起过 | App 经 Tailscale 对仿真联调 |
| 分步流程、网页任务页 | 2026-12-22/23 已上实机：单块投放、两层叠放成功，整轮 4 次均未通过（[板4 记录](../records/hardware-tests/2026-12-22-board4/README.md)）；2026-11-20 规划器按实机记录改进后，离线跑 28 次实机扫描：够得着的 152 块全部能规划抓取，抓 + 放 139/163，实机夹住过的 7 块全部规划得出（[34](../docs/current/34-仓库结构与应用版本.md) §8）；「开始」已切到分步流程（旧流水线归档，代码整理结论，不等于实机结论） | 三种布局整轮通过；带桶随机布局投对 8/20（旧流水线 9/20） |
| 手机双摇杆 | **未上实机**；速度上限 40°/s 未量 | 已联调 |

板上那份代码以本目录为准；2026-11-19 整理时跳板手机离线，没能和板上的副本逐文件比对。
