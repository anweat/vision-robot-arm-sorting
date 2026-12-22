# 语3 手势等待位现场验证（2026-12-22，Atlas）

日期：2026-12-22。设备：Atlas 200I DK A2（`davinci-mini`）。板侧已部署的 `63009a2` 硬件服务监听 `127.0.0.1:8766`；语3分支的 `app/src/interact/gesture_wait.py`（sha256 `a11f770f28a614f3328b4159a23cd983f4e0ec17435302a47e50b675558533ce`）与 `arm_limits.json` 复制到板卡临时目录 `/tmp/gesture-field/`，通过 `PYTHONPATH` 使用；**没有把语3分支部署到 `/root/arm-app`**。没有启动网关或武装，没有发送运动指令。

前置：用户现场确认安全后，已在 17:40（板端 UTC）用 safe_arm 执行折叠位到 `gesture_view` 的 25 段恢复（见 [执行记录](../2026-12-22-folded-recovery/README.md)）。执行后回读 `[90,60,79,39,92,0]`；每次采样的起始和结束状态都核对为 `waiting() == true`（前四轴在 `gesture_view ±4°` 内、静止、回读新鲜），机械臂位姿全程不变。采样时只有硬件服务运行；`8080/8765/8090` 无监听，没有网关、没有武装、没有流程任务。

## 采样方法

板端用 `sampler.py` 约 6 Hz 调用 `Client.state()` 与 `gesture_wait.Reader.read()`，记录每次返回的 `label`、`conf` 和相对时间；每次对当前新帧请求一次真实 NPU 手势模型。`sampler.py` 在 `records/hardware-tests/2026-12-22-gesture-field/` 保存，逐帧原数据在下面的 JSONL 中。表里的“达到阈值”指 `conf >= 0.6`；`potential_triggers` 是按 `config/interaction.json` 的阈值 0.6、连续 3 帧同标签在本地计算的候选序列（为报告用，不发送给网关，也没有执行任何指令）。

## 结果

| 样本 | 时长 | 帧数 | 模型输出标签分布 | 达到阈值帧数（标签） | 最高置信度 | 结论 |
|---|---:|---:|---|---:|---:|---|
| 无手基线 | 15 s | 90 | fist 84、like 6 | 0 | 0.3732 | 该场景 15 秒内无手帧没有达到阈值，候选触发序列 0 |
| OK 第一次尝试 | 6 s | 36 | palm 7、fist 22、ok 1、like 6 | 12（palm 3、fist 9） | 0.8564 | 用户反馈当时姿势或位置可能不对；**不计入模型准确率**，保留原始数据 |
| OK（重试，用户确认姿势正确） | 8 s | 48 | ok 48 | 48（ok 48） | 0.9999 | 48/48 帧识别为 ok 且达到阈值（100%） |
| 张掌 palm | 6 s | 36 | palm 36 | 36（palm 36） | 0.991 | 36/36 帧识别为 palm 且达到阈值（100%） |
| 握拳 fist（用户确认没有伸拇指） | 6 s | 36 | like 36 | 36（like 36） | 0.9975 | **正确 fist 0/36 帧**；全部被识别为 like，置信度很高 |
| 握拳重测（用户要求再测一次） | 6 s | 36 | like 36 | 32（like 32） | 0.8971 | **再次全部被识别为 like**；正确 fist 0/36 帧 |
| 握拳换另一只手重测 | 6 s | 36 | fist 30、like 4、palm 2 | 25（fist 23、like 2） | 0.979 | 标签 fist 30/36（83.3%），但达阈值正确 fist 23/36（63.9%）；仍有 4 帧 like（2 帧 ≥0.6） |
| 点赞 like | 6 s | 36 | like 31、palm 5 | 1（like 1） | 0.6363 | 标签正确 31/36，但达到阈值仅 **1/36 帧**，没有连续 3 帧达到阈值 |

四次用户确认手势（OK 重试、张掌、握拳、点赞）合计 156 帧中，标签正确且达到阈值的帧为 **85/156（54.5%）**；其中握拳 0/36、点赞 1/36。各样本时长不等，这个总数只用于索引，不应当作均衡数据集准确率。

## 现场验收结论

- **无手基线**：本次平视等待位、当前场景和操作员下，15 秒 90 帧没有达到阈值的误识别；`waiting()` 在采样起止都为 true。证据范围仅限本次单场景、单操作员，未测试不同操作员/光照。
- **OK、张掌**：本次采样识别正常。
- **握拳**：同一只手两次采样共 72 帧全部被识别为 `like`（最高 0.9975 / 0.8971；两次分别 36/36、32/36 帧达到阈值），正确 `fist` 0/72 帧；换另一只手重测后，标签 `fist` 30/36、达到阈值且正确 `fist` 23/36，但仍有 4 帧 `like`（其中 2 帧达到阈值）。识别结果**对具体手/姿势很敏感**，仍存在握拳被映射成 `gripper:open` 的风险；不能据此启用武装手势控制。
- **点赞**：标签多数正确但置信度几乎都低于阈值，不能可靠触发。
- 因此 **语3 现场验证未通过**；只保留等待位姿态门控、3 连续帧、去抖等规则，不能据此开启武装手势控制。未启动网关/未武装，本次没有向任何映射指令发送请求，也没有移动机械臂。需要模型侧（手势分类，板3 样本）或交互规则负责人继续处理。

## 原始数据

- [gesture-sample-nohand.jsonl](gesture-sample-nohand.jsonl)
- [gesture-sample-ok-attempt1.jsonl](gesture-sample-ok-attempt1.jsonl)（不计入准确率）
- [gesture-sample-ok.jsonl](gesture-sample-ok.jsonl)
- [gesture-sample-palm.jsonl](gesture-sample-palm.jsonl)
- [gesture-sample-fist.jsonl](gesture-sample-fist.jsonl)
- [gesture-sample-fist-repeat.jsonl](gesture-sample-fist-repeat.jsonl)
- [gesture-sample-fist-other-hand.jsonl](gesture-sample-fist-other-hand.jsonl)
- [gesture-sample-like.jsonl](gesture-sample-like.jsonl)
- [summary.json](summary.json)、[sampler.py](sampler.py)

采样结束后已停止硬件服务，`8766/8765/8080/8090` 无监听；机械臂停在 `[90,60,79,39,92,0]`。
