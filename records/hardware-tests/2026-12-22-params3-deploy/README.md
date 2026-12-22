# 参3 板侧部署核对（2026-12-22）

日期：2026-12-22。设备：Atlas 200I DK A2（`davinci-mini`，aarch64）；电脑与板卡经网线直连，沿用当次已认证的 SSH 会话，没有写入密码。代码基线：`63009a2e9384d41f066f4d72aca2dd54cc397dbe`（`dual/host-board` 上 PR #25 合并后的提交）。

本次只做部署、离线测试和只读启动。未发送任何运动指令，未移动机械臂。测试开始前 8080/8765/8766/8090 均无监听；核对结束后已停止临时启动的硬件服务，板卡回到无服务端口状态。

## 1. 板侧离线测试

板侧独立环境（Python 3.12.10、NumPy 1.26.4、OpenCV 4.11.0.86、ONNX Runtime 1.32.0）中，对 `63009a2` 的隔离副本运行 `app/run_offline_tests.py`：

| 套件 | 用例数 | 失败 | 错误 | 跳过 | 退出码 |
|---|---:|---:|---:|---:|---:|
| app/tests | 504 | 0 | 0 | 8 | 0 |
| dev/tests | 131 | 0 | 0 | 0 | 0 |
| 合计 | 635 | 0 | 0 | 8 | 0 |

完整日志见 [board-offline-tests.log](board-offline-tests.log)，运行前状态与部署前盘点见 [board-preflight-and-before-state.txt](board-preflight-and-before-state.txt)。

## 2. 部署与 config/site 保护

部署前：

- `/root/arm-app`：没有 `VERSION`，没有 `config/site/`；旧部署的 `board_check.py` 没有参数哈希段，`deploy.sh` 没有 `site.keep`。
- `/root/arm-hw`：`VERSION=fd94ea6`，没有 `config/site/`。
- 两处均无 8080/8765/8766/8090 服务在监听。

在一次部署中，把测试通过的 `63009a2` 的 `src`、`config`、`scripts`、`contracts`（app 另含 `samples`）按 `deploy.sh` / `hardware_deploy.sh` 的同一替换流程部署到 `/root/arm-app` 与 `/root/arm-hw`（替换前把板上 `config/site` 存为 `site.keep`，替换后放回）。板上原本没有 `config/site/`，首次部署创建了仓库里的现场层。

为了证明确实保留的是板上现有现场层、不是重新从仓库拷回，在两处的 `config/site/` 各加了一个临时标记文件，然后再次部署：

- `/root/arm-app/config/site/lab.json`：部署前 `5b2e9024f4ad44e50f66f891085679273f1b02bb2d563d4c2b0386ddc1ba5a86`，部署后相同；标记文件哈希不变，随后删除标记文件。
- `/root/arm-hw/config/site/lab.json`：同样前后均为 `5b2e9024…ba5a86`；标记文件保留，随后删除。

原始输出见 [site-preservation-check.txt](site-preservation-check.txt)。最终两处的参数文件哈希一致：

| 文件 | sha256（63009a2 的 LF 原件，两侧相同） |
|---|---|
| `config/motion_planning.json` | `18226f68ef57a0613e87d75f9e2bb383d97ea72b82c84002046fdcd2bce6ebf7` |
| `config/planning_tuning.json` | `acf6498350ff50baaf257afab7fba49860c13219e95946af2d4d88db84700e47` |
| `config/arm_limits.json` | `2b363e65b7fddeef5492b4990bd724507810e214f6f9844d7ef7403160885aab` |
| `config/site/lab.json` | `5b2e9024f4ad44e50f66f891085679273f1b02bb2d563d4c2b0386ddc1ba5a86` |

`/root/arm-hw/VERSION` 为 `63009a2`；`/root/arm-app` 的 `deploy.sh` 本身不写 `VERSION`，因此仍不存在该文件。部署后各 `.sh` 通过 `/bin/sh -n` 语法检查，`file` 显示为 LF 的 POSIX shell 脚本。

### 行尾问题（部署包）

第一次部署包是从 Windows 工作树直接打包的，`core.autocrlf=true` 使 `*.sh` 带 CRLF；板上 `/bin/sh hardware_up.sh` 在第 7 行报 `set: Illegal option -`，无法启动硬件服务。改用 `git -c core.autocrlf=false -c core.eol=lf archive 63009a2 app/...` 生成 LF 归档并重新部署后恢复正常。

同时，配置文件的 sha256 对行尾敏感：Windows 工作树里 `app/config/site/lab.json` 是 CRLF，sha256 为 `d377595a…12ead`；`63009a2` 的 LF 原件（板上最终状态）是 `5b2e9024…ba5a86`。两者参数值相同，但 `board_check.py` 提示“电脑上 sha256sum 应相同”在当前 Windows 检出的 CRLF 下会对不上。建议代码侧在 `.gitattributes` 约束文本文件为 LF，或明确用 `git show <commit>:<path>`、`git -c core.autocrlf=false archive` 取 LF 原件比较。本次核对与下文哈希均以 LF 原件为准。

## 3. 两侧参数一致性（board_check）

只读启动 `/root/arm-hw/scripts/hardware_up.sh`（默认 `/root/arm-app/venv-vision` 解释器），读取 `GET http://127.0.0.1:8766/api/v1/info`，再运行 `/usr/bin/python3 /root/arm-app/scripts/board_check.py --json`，最后停止服务。

- `/api/v1/info`：`commit=63009a2`、`node=board`、`opencv=4.10.0`、`numpy=1.24.2`；`motion.limits_deg["5"]=[90.0, 175.0]`；`blocks4`、`official`、`gesture` 三个模型 `ready`（`om`）；相机 `usb`，麦克风 `available=true`。完整值见 [hw-info.json](hw-info.json)。
- `board_check.py` 中与参3相关的两项都通过：
  - `params.site`：`现场参数 config/site/lab.json sha256 5b2e9024f4ad…`
  - `params.j5`：`硬件服务 :8766 J5 限位 [90.0, 175.0]，参数层 [90.0, 175.0]（8 ms）`
  - 默认层哈希与上表一致。
- `board_check.py` 总退出码为 1，因为本次没有启动相机服务（8080）、旧控制台（8765）和网关（8090），另外没有手机 USB 共享网卡；这些与参数一致性无关。完整输出见 [board-check.json](board-check.json)，汇总见 [board-final-state.txt](board-final-state.txt)。

## 4. 遗留

1. **常驻计算环境已备好但尚未切换**：2026-12-22 已把 3.12 的 aarch64 wheel 存进 `/root/arm-app/wheels/` 并写 sha256，已建 `/root/arm-app/venv312` 并离线安装、验证导入（见 §5）。但 `board_up.sh`、`hardware_up.sh` 仍指向 `venv-vision`（本次硬件服务报 OpenCV 4.10.0 / NumPy 1.24.2），脚本接线和“哪些服务改用 venv312”尚未决定；硬件服务使用课程环境的 Arm_Lib，切换不能只改解释器路径。按 55 §4.2，正式切换后需要重跑板1；本次参3核对不把“已切换”记为完成。
2. **Windows 工作树的 CRLF 问题**：见 §2；需要代码侧决定是否加 `.gitattributes` 或改部署打包方式，使从 Windows 部署也不会把 `.sh` 写成 CRLF，且两侧哈希比较有统一口径。
3. 本次未运行 `board_up.sh` 的相机/控制台/网关全链路，未动臂，未做板2/板4实机验收。

## 5. 常驻运行时准备（2026-12-22 17:15，未切换）

- `/root/arm-app/wheels/` 新增 8 个适用于 Python 3.12 的 aarch64 wheel：`opencv-python-headless 4.11.0.86`、`numpy 1.26.4`、`scipy 1.17.1`、`PyYAML 6.0.4`、`onnxruntime 1.32.0`、`flatbuffers 26.12.11`、`packaging 26.4`、`protobuf 7.37.0`；原有 OpenCV 4.10.0.84 wheel 保留。清单与哈希见 [python312-wheels.sha256](python312-wheels.sha256)，板上 `sha256sum -c` 全部 OK（[wheels-upload.txt](wheels-upload.txt)）。
- 把隔离测试用的独立 Python 3.12.10 复制到 `/root/arm-app/python312`，并创建 `/root/arm-app/venv312`；在 `--no-index --find-links /root/arm-app/wheels` 下安装上述 wheel，导入验证 `cv2 4.11.0`、`numpy 1.26.4`、`scipy 1.17.1`、`onnxruntime 1.32.0`，且 `cv2.aruco.ArucoDetector` / `DetectorParameters` 存在；从 `/root/arm-app` 可导入 `planning`、`perception`、`solve`、`params.compute`、`flow.capabilities`。见 [venv312-install.txt](venv312-install.txt)、[venv312-imports.txt](venv312-imports.txt)。
- 入口验证：`/root/arm-app/venv312/bin/python src/web/serve.py --help` 和 `src/flow/cli.py --help` 均返回 0；把 `src`、`src/teleop`、`src/adapters`、`src/web` 加入路径后可导入 `flow.orchestrator`、`flow.steps`、`flow.actions`、`web.serve`（见 [venv312-entrypoints.txt](venv312-entrypoints.txt)、[venv312-flow-imports.txt](venv312-flow-imports.txt)）。
- 用 `/root/arm-app/venv312/bin/python` 在 `63009a2` 的隔离代码副本上运行 `app/run_offline_tests.py`：`ran=635 fail=0 err=0 skip=8`（app 504 项 OK、跳过 8；dev 131 项 OK），退出码 0；见 [venv312-tests.log](venv312-tests.log)。这验证的是新常驻运行时的依赖与测试，不代表启动脚本已切换到它。
- 网关冒烟（只读，未启动任何任务）：临时用 `/root/arm-app/venv312/bin/python src/web/serve.py --hardware http://127.0.0.1:8766 --port 8090 ...` 与硬件服务一起启动，`/api/health` 返回 HTTP 200、`ok=true`、`mode=manual`、`console=null`、`console_ready=false`（旧控制台未启动）；随后停止网关与硬件服务，端口回到无监听。这只证明 venv312 能启动网关进程，不是流程执行或实机验收。见 [gateway312-smoke.txt](gateway312-smoke.txt)。
- **尚未接到任何启动脚本**：`/root/arm-app/scripts/board_up.sh` 仍定义 `VPY=/root/arm-app/venv-vision/bin/python`（控制台与网关共用），`hardware_up.sh` 默认 `ARM_PYTHON=/root/arm-app/venv-vision/bin/python`。另外 `app/scripts/board_up.sh` 在 PR #26 还有未合并改动，所以本次先只准备环境，不在板侧改启动脚本。
- **接线建议（未实现）**：待 PR #26 合并后，把 `board_up.sh` 里旧控制台的解释器与网关/`--flow-python` 的解释器分开，网关与流计算使用 `/root/arm-app/venv312/bin/python`，旧控制台保留 `venv-vision`；`hardware_up.sh` 暂继续用 `venv-vision`，因为硬件服务依赖课程环境的 `Arm_Lib`/Ascend 组件（3.12 环境未装这些）。是否把硬件服务也迁到 3.12 需要代码侧先解决这些依赖。改脚本后要在板上重新启动并复跑板1；本次没有改。
