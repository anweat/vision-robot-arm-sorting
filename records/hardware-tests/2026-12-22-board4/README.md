# 板4 实机验收阶段记录（2026-12-22，Atlas）

**状态：部分完成，整轮未通过。** 只读核对、空跑、单块投放、叠放实机有成功记录；整轮 `sort` 多轮实机尝试没有一次通过（J5 超限规划、空爪/重定位、verify ghost）。没有修改产品代码；另外发现了并行会话的板4日志，见文末说明。

日期：2026-12-22（板端 UTC），设备 Atlas 200I DK A2（`davinci-mini`），`/root/arm-app` 为 `63009a2`，地图 `map_a4_v4`，硬件服务 `127.0.0.1:8766`。所有实际动臂都由用户现场安全确认后进行；网关未启动、未武装；相机控制台/网关为了独立测试保持关闭。日志在 [logs/](logs)（全部为板端命令输出复制件；包括场景截图）。

## 1. 只读核对

- `board_check.py --json`：硬件 8766 在、三模型 ready、`params.site` / `params.j5` 一致（J5 `[90,175]`）；退出码 1 只因为 camera/console/gateway 未启动；另有 phone link/load 警告。
- `orchestrator.py --script config/flows/sort.yaml --check` 与 `stack.yaml --check` 均 `ok`。
- 记录：`logs/board4-readonly-checks.out`。

## 2. 空跑（不动臂）

- `carry.yaml` 用真实历史扫描空跑：3 块均规划/模拟搬运成功（8.9 s，sorted=3）；`board4-dryrun-carry.out`。
- `sort.yaml` 无桶桌面空跑：3 块因“没有对应的桶”跳过（不是流程崩溃）；`board4-dryrun.out`。
- 桶/物块摆好后 `sort.yaml` 空跑：b2 kitchen→bin2、b1 hazard→bin3 规划成功；黄 other 按两桶映射到 bin3（`sorting.json category_to_bin`）；`board4-setup-dryrun.out`。这些空跑只验证规划，不代表实机抓取一定成立（见整轮）。

## 3. 单块实机

- `board4-setup2-194627` 扫描后，把绿色 kitchen b2 从 `[1.35,23.17]` 抓进 bin2（`--to-bin bin2`）：
  - 规划 11 步，所有 J5 在限位内；
  - **执行 11/11 步、ok=true、抓取后 holding 129、release 后回位**；
  - 重扫 `board4-single-after-195004` 绿色块在 bin2 内 `[0.0955,0.1455]`。
- 自动 `verify` 返回 `ok=false`：bin2 附近额外检测到 `recyclable` 块 `[0.0444,0.1571]`（4 视角，场景图在桶沿上），桌面块数从 4 变 5；抓取投放动作本身成功，但 verify 不能算通过。
- 记录：`logs/board4-single-all.out`、`logs/board4-single-after.out`、`logs/board4-single-after-scene.png`。

## 4. 整轮实机尝试（未通过）

1. `board4-full-run-202514`（20:25:14–20:27:05，109.5 s）：绿色 kitchen 成功进 bin2；红 hazard b1 的 plan 返回 `ok=true` 但 pick/place `j5=259.0`、`j5_verified=false`；`grasp` 被硬件拒绝 `servo 5: target 179 outside course limit [90,175]`，无动作；`grasp_failed` alarm，`stopped`，sorted=1，未到 verify。计划在 `blocks/b1/plan.json`；日志 `board4-full-run-result.out`、`board4-full-run-diagnose.out`。
2. `board4-full-run2-205156`（0.0 s）：扫描前安全检查发现 J6 读回 110° 落在夹持区间，要求先张爪；在观察位把空夹爪打开到 29° 后重跑。
3. `board4-full-run3-205217`（20:52:17–20:59:54，455.7 s）：
   - `state=done`、`sorted=2`、`missed=0`、`skipped=0`、**alarms=1**；
   - 黄 other b1：初始计划 j5=135.5 verified=true；`grasp` 5 步完成，但 `check` 空爪（读回 132°）；自动 back_off 后重扫、`relocate` 偏移 2.2 cm；重规划 j5=253.5、verified=false，`grasp` 被硬件拒绝 `servo 5: target 177 outside course limit`；back_off 也同样被拒，alarm；
   - 红 hazard b2 → bin3 成功（holding 129）；绿 kitchen b3 → bin2 成功（holding 130）；
   - 收尾 verify 失败：仍有 ghost/碰动，`桌上 3→5 块（放走 2，预期 1）`、仍报 b3 在桌上、b1 被碰动；
   - 因此 455.7 s 不是有效整轮通过，不能与旧基线 682 s 直接比较。日志 `board4-full-run3-result.out`；session 板端 `/root/arm-app/data/flow/board4-full-run3-205217`。

整轮前后也做了多轮离线 `avoid_j5` / yaw / 位置搜索（`board4-yellow-*search.out`、`board4-red-*search.out` 等），确认：规划器会把 `j5_verified=false` 的候选以 `ok=true` 返回，直到执行时硬件才拒绝；这是整轮未通过的关键缺陷。此为验收发现，本次**没有改产品代码**。

## 5. 叠放实机（成功）

按 `stack.yaml` ST1 两层摆放（地图坐标 cm：塔底 +3,18.5；供块 −9,18.5；该脚本只需两块物块）：

- 初始 `board4-stack-setup-214635` 扫描两块：红 hazard b2 `[3.44,18.72]`（塔底）、黄 other b1 `[-1.92,21.8]`；stack 空跑：红作塔底，黄叠上 10 步；但 dry-run 的 source 方式仍看到 `class=None` ghost b3（实机 refine 扫描会去掉）。实际 `board4-stack-run-214926`（21:49:26–21:50:24，56.6 s）真实 scan 找到 **2 块、2 桶**，plan b1→on b2；`grasp b1` 被硬件拒绝 `servo 5: target 178 outside course limit`，无动作；停在 grasp，sorted=0、alarms=1。
- 离线 yaw 搜索：黄块原地旋转偏移 +5°～+45°（或 −45°/−60°）时，黄叠到红的 pick/place `j5_verified=true`（+20° 时 J5=107°/93.5°）；不转时 J5=263.5/270 超限。
- 用户把黄块原地旋转约 35° 后，`board4-stack-setup3-215508` 重扫：黄 b1 `[-1.98,21.74]` yaw 33.5°，红 b2 `[3.51,18.67]` yaw −7.8°；黄叠到红的 plan 为 pick/place **J5=92°、j5_verified=true**。
- **`board4-stack-run2-215623` 实机（21:56:23–21:57:49，84.8 s）成功**：
  - scan 2 块、2 桶（5 个单视角 ghost 按噪声去掉）；
  - b2 hazard 作塔底不动；b1 other 规划 10 步叠到 b2；
  - `grasp` 5 步完成、`check` holding 129、`place` 完成、`home` 和灭灯完成；
  - **`state=done`、sorted=1、missed=0、skipped=0、alarms=0**。
  - 之后在不移动机械臂的情况下用相机拍照（`logs/board4-stack-after.jpg`），画面可见黄色块叠在红色块上方，底部露出红色块侧面。
- 叠放的 session：`board4-stack-setup3-215508`、`board4-stack-run2-215623` 在板端 `/root/arm-app/data/flow/`；本地日志 `board4-stack-*.out`、`board4-stack-setup*.out`。

## 6. 结论

- **通过/成功**：只读核对、空跑、单块投放动作、两次叠放规划验证后的叠放实机。
- **未通过**：板4 整轮 `sort` 实机（没有一次 `sorted=3` 且 verify 通过）。阻塞是 flow/planning 的 J5 候选未过滤（`j5_verified=false` 仍返回 ok）以及空爪/重定位后的重试路径；另外 verify 受 ghost 计数影响。
- 叠放测试后，板4 不能整体标为通过；整轮与叠放均已留下日志。没有修改产品代码。

## 7. 证据位置与并行会话

- 本目录 [logs/](logs) 有约 74 个 `.out` 和场景图/照片（含早期 setup、红/黄块 yaw/位置搜索、整轮和叠放）；`board4-readonly-checks.out`、`board4-dryrun-carry.out`、`board4-full-run3-result.out`、`board4-stack-run2-result.out` 是最关键的几份。
- 板端保留的原始 session 路径（未随本次 PR 复制到本地）：`/root/arm-app/data/flow/board4-setup*`、`board4-full-setup*`、`board4-full-run*`、`board4-stack-*`、`board4-single-after-*` 等。日志复制自板端命令输出；登录助手在试图打包取回前到达 1 小时时限退出，所以 session JSON 原文件未在 PR 中。
- `logs/board4-full-run4-result.out`、`logs/board4-layout*`、`logs/board4-live-*` 等是同一时间另一并行会话在板卡上产生的输出（不是本会话发起）；它们留在日志目录作背景，本记录的判定不依赖它们。有并行会话说明这两次操作之间可能改过运行代码/现场，特此注明。
