# 折叠位到手势等待位的 safe_arm 恢复路径离线核对

日期：2026-12-22。Windows，Python 3.12.10。当前语3分支 `bf1934e`；`safe_arm.py`、`arm_limits.json`、`planning/` 和 `workspace.py` 相对板侧已部署的 `63009a2` 未变，新增的只有语3的 `interact/gesture_wait.py`。**未连接设备、未发送任何指令、未加载 Arm_Lib**。

## 输入与目标

- 起始读数取 [gesture-recheck 连续两次一致的回读](../2026-12-22-gesture-recheck/recovered-joints.log)：`[90, 183, -6, -3, 92, -3]`。
- 目标 `[90, 60, 80, 40, 92, 0]`：`gesture_view` 的前四个轴；J5 保持当前 92°；J6 从 -3° 回到课程下限 0°。前四轴满足 `gesture_wait.waiting()` 的 `gesture_view ± 4°` 判断（J5/J6 在该判断中是 `null`，不约束）。

## 结果

在本分支上用 `safe_arm` 自己的 `validate_target`、`plan_segments`、`check_keep_out`、`run_segments`（内存假臂）检查，并用 `planning.checks.pose_check` 逐段采样：

| 项目 | 结果 |
|---|---|
| 分段数 | 25 |
| 最大单步变化 | 5°（配置 `max_step_deg`） |
| 首段 | `[90, 178, -3, -1, 92, -3]`（相对原读回 J2 降 5°、J3 升 3°、J4 升 2°） |
| 末段 | `[90, 60, 80, 40, 92, 0]` |
| 每段 `validate_target` | 全部通过（含越界关节逐步回到范围） |
| 每段 `check_keep_out(recover=False)` | 全部通过；整条路径余量 5.926 cm |
| 逐段几何采样最小余量 | 禁入区 59.26 mm、平台网格 12.12 mm、指尖-桌面 175.53 mm、连杆-桌面 67.36 mm |
| 内存 `run_segments` 模拟 | 25 条指令与计划逐条一致，无非分段事件 |
| 最终 `waiting()` 姿态判断 | true |

第 1–20 段中仍有 J3/J4/J6（以及后续的 J6）低于课程下限；它们每段都在向范围内靠近，`validate_target` 对“已经在软限位外、只能朝范围走”的关节允许这样，J6 到第 21 段回到 0°，此后所有关节都在课程范围内。此前的[控制器路径核对](../2026-12-22-gesture-path/README.md)之所以全拒绝，是它要求每个段末都落在课程范围内，并使用了控制器 `_start_base` 把 J2=183 截到 180 的分段；这条 `safe_arm` 路径不经过该截断，首段只按实际读回移动 5°。

## 板侧 plan-only 复核（未执行）

2026-12-22 板端时间 17:02:58，在已部署 `63009a2` 的 `/root/arm-app` 中只运行 `safe_arm.py move`、**不带 `--execute`**，用实际回读做一次计划：

```text
current [90, 183, -6, -3, 92, -3] -> target [90, 60, 80, 40, 92, 0]
segments 25, keep_out_margin_cm 5.9, step_deg 5.0, segment_ms 800, plan_rc=0
```

这与离线结果一致，且这一步没有发送任何运动指令、没有占用硬件服务（8080/8765/8766/8090 无监听）。原始输出见 [board-plan-only.txt](board-plan-only.txt)。

## 尚未做

- 这是**离线几何/软件检查**，不能证明现场安全，也不是实机验收。模型未覆盖线缆干涉、全部自碰和现场障碍；从折叠位展开还需现场清空并有人全程观察。
- 执行需在用户现场确认后，用板上 `safe_arm`（只用六舵机批量写入、每段读回核对）走这条 `--set` 路径；每段读回偏差超过 4° 会触发保留/退避并停止。命令草稿（未执行）：
  `cd /root/arm-app && ./venv-vision/bin/python src/adapters/safe_arm.py move --set 1=90 --set 2=60 --set 3=80 --set 4=40 --set 5=92 --set 6=0 --execute`
  先确认 `/root/arm-hw` 的硬件服务已停止、没有其他进程占用舵机总线。
- 若改用其他 `--step` 或 `--segment-ms`，分段会改变，需重新运行本核对。语3 现场验证和板2/板4 仍未执行。

## 复现

从仓库根目录：

```bash
python -B records/hardware-tests/2026-12-22-folded-recovery/audit.py --out data/folded-recovery-check
```

产物见 [summary.json](summary.json)、[segments.csv](segments.csv)、[segments.json](segments.json)。

> 2026-12-22 补充：这是对折叠态的一条候选恢复路径的离线核对；尚未执行，现场安全确认后再谈动臂。
