# 新工作台仅 `--hardware` 的手动控制适配（2026-12-23）

状态：**离线测试通过，实机空载 J6 实测通过**；`drive` / `move_to` 仍是单元测试覆盖，未做实机节拍/安全边界联调。

## 改动

- 新增 `app/src/web/hardware_console.py`：`HardwareConsole` 适配器，给新网关提供旧 `Console` 的 `status/enable/takeover/heartbeat/speed/led/beep/goto/set_joints/gripper/move_to/drive/stop` 接口，底层经 `hardware.client.Client` 调 `/api/v1/motion/state`、`motion/lease`、`motion/run`、`motion/stop`、`motion/signal`。
- `app/src/web/serve.py`：当只配置 `--hardware http://127.0.0.1:8766` 且没有 `--console` 时，`State` 自动装配 `HardwareConsole`，轮询它的状态；手动控制与流程都走 8766，不再需要旧控制台 :8765。`stop_all` 请求硬件 `motion/stop`，未确认返回 502；`State.arm()` 能映射硬件回读/FK/夹爪状态。
- `app/tests/test_web_serve.py`：新增 `HardwareManualConsoleTest` 等适配器单测；`app/data` git symlink 在 Windows checkout 下为文本文件，跑测试前临时换成真实目录，测完恢复（未改仓库代码）。

## 离线验证

`python -X utf8 -m pytest app/tests/test_web_serve.py -q` → **44 passed**（2026-12-23，Windows，Python 3.14）。

## 实机验证

板卡 `/root/arm-app` 为 `63009a2`，部署 `serve.py`、`hardware_console.py` 后只重启网关：

```
./venv-vision/bin/python src/web/serve.py --hardware http://127.0.0.1:8766 --lan --port 8090 --token … --log data/web/log.jsonl --flow-python /root/arm-app/venv312/bin/python
```

- 没有 `--console`，旧控制台 :8765 和旧相机 :8080 均未启动；硬件服务 :8766 在运行。
- 网关 `/api/health`：`console=http://127.0.0.1:8766`、`console_ready=true`。
- 网关 `/api/status`：`arm.attached=true`，`joints_deg=[89,105,5,5,92,31]`，`tip_cm=[0.24,13.83,4.02]`。
- `POST /api/cmd {"cmd":"speed","speed":20}` → `ok=true`，范围 3–40°/s，默认 20。
- 用户现场确认空载后，通过同一新网关：
  - `POST /api/cmd {"cmd":"set_joints","joints_deg":[89,105,5,5,92,60]}` → `ok=true, steps=4, executed=true`；回读 `joints_deg=[89,105,5,5,92,59]`（J6 约 60）。
  - `POST /api/cmd {"cmd":"gripper","action":"open"}` → `ok=true, holding=false, readback=29`。
  - 最终 `/api/status`：`joints_deg=[89,105,5,5,92,29]`，夹爪 open，holding=false，arm 空闲。
- 以上只用了新网关 8090 → 硬件服务 8766，旧控制台没有启动。

## 限制

- `drive`（摇杆）在网关侧用 `motion_policy.drive_goal` + 后台 `motion/run` 循环实现，0.3 s 无更新/零杆量自动停；没有实机节拍/安全边界验证，刷新频率可能低于旧控制台内嵌 loop。
- `move_to` 用 host 的 `motion_policy.cartesian_goal` 逐 0.5–5 cm 步提交 `motion/run`，没有实机联调；J5/J6 null 沿用硬件当前值以保持夹持。
- `status()` 的限位/速度范围来自 host 同一份配置；板卡配置若不一致，由硬件服务提交时拒绝。
- 硬件模式下 `/api/blocks`（仿真世界）仍为空，仿真世界接口只属于旧控制台。


## 三维视图空白修复（同日下午）

板卡只部署 `/root/arm-app`，原 `arm_mesh.MESH_PATH` 指向仓库的 `dev/sim/assets/web_meshes.json`，板上有 `/api/arm/meshes` 501 导致前端 glView 未就绪、3D 空白。现在把同一网格打包到 `app/assets/web_meshes.json`，`arm_mesh.py` 优先读 app 内文件、旧开发树作为回退。部署验证：/api/arm/meshes 200，状态 frames/tip 正常。
