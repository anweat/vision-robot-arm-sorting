# 语3 重连复查与合并验证

## Windows 合并验证

2026-12-22，Windows，Python 3.12.10，语3 合入目标分支 63009a2 后的提交 688ef4a。没有调用真实设备。运行 `python -X utf8 app/run_offline_tests.py`。

| 环境 | 测试总数 | 失败 | 错误 | 跳过 |
| --- | ---: | ---: | ---: | ---: |
| [原检出目录](merged-windows.log) | 643 | 0 | 4 | 9 |
| [隔离副本](merged-junction.log) | 643 | 0 | 0 | 9 |

Windows 日志已替换用户目录与工作区前缀。原目录 core.symlinks=false，Git 索引中 app/data 为指向 ../data 的符号链接，Windows 检出为 7 字节普通文件。4 个 test_web_serve 用例创建 app/data/flow 时均报 WinError 183。用 git archive 导出同一提交，在独立目录解包时跳过 app/data，创建空的 data 目录并用 PowerShell New-Item -ItemType Junction 将 app/data 指向它后复跑。原目录的链接问题仍在。复跑日志中另有两次 127.0.0.1 请求连接重置（WinError 10054），未造成测试失败。

## Atlas 同版本重连复查

2026-12-22，Atlas 200I DK A2（davinci-mini），沿用 12 月 17 日的 1b5822a 和隔离环境，未在板上运行合并版。现场确认机械臂静止、夹爪空、周围已清空、手势监听和武装已关。纸、桶、光照和速度档不适用。时间戳保留板卡原值。

1. SSH 恢复后，系统识别 I²C-7 控制器，/dev/i2c-7 存在。未发现 /root/arm-app/config/site/ 目录，本次未部署，不能验收参3。
2. 校验代码和环境的四份归档，在临时目录用 Python 3.12.10 运行 `python app/run_offline_tests.py`。[板侧日志](atlas-offline.log) 共 638 项，失败 0、错误 0、跳过 8，退出码 0。
3. fuser 未报告 I²C 或相机占用。使用板上 venv-vision、Arm_Lib 0.0.5，在 safe_arm.exclusive_lock 内调用一次 Arm.read()，由 sys.settrace 统计 OSError 和行号。[回读日志](atlas-readback.log) 六轴均为 null，等待位判定 false，现场前置核对未通过。read_exit=0 仅表示脚本正常退出。
4. 核对板端源文件，Arm_Lib.py 第 193 行出现 60 次、safe_arm.py 第 209 行出现 126 次 Errno 5（含重试）。两处都在总线 7 上向地址 0x15 发送角度查询的 write_byte_data 阶段报错，未取得角度，无法据此判定具体硬件故障。

已停止硬件操作，未发送运动指令、未开相机、未调整参数。需核实控制板供电和通信连接，恢复有效回读后再验证平视位与连续手势。

## 同日现场切换至 ON 后

现场人员确认上层开关已切至 ON、蓝灯亮，机械臂静止无异常，夹爪空、周围清空、监听和武装关闭。Atlas 未重启，复用上述 1b5822a 临时目录和已通过的 638 项测试，重新核对测试日志后按同一方式调用一次 Arm.read()。

[切换后读数](on-readback.log) 仍为六轴 null，等待位判定 false。两处 Errno 5 计数仍为 60、126（含重试）。随后只读取 dmesg，筛选 i2c、82060000、smbus 并保留末 12 条。[内核摘录](on-kernel.log) 显示 I²C-7 多次报告 slave address not acknowledged。0x15 来自 Arm_Lib 配置，内核摘录本身未打印地址。蓝灯亮时仍未取得应答，尚不能区分接线、供电或控制板故障。已停止操作，未动臂、未采集手势。

## 同日线缆接稳后复测

现场人员报告一根线曾松动，复测前确认已接稳，具体是哪根线尚未确认。现场安全条件与上一轮相同。Atlas 未重启，沿用 1b5822a 同一目录并核对原 638 项测试结果，未重复运行整套测试。按相同方式调用一次 Arm.read()，前后读取 /proc/uptime，随后提取 dmesg 中 I²C-7 的最后两行。

[本轮读数与内核日志](wire-readback.log) 显示六轴仍全为 null。检查区间为开机后 1397.93 至 1406.09 秒，内核在 1406.010789 和 1406.070912 秒记录地址无应答，均在本轮内。现场验收仍受阻，未动臂、未开相机，已停止检查。

## 12 月 22 日最后一次只读复查，通信恢复，等待位未通过

Atlas davinci-mini，现场确认接线稳定、空爪、静止、周围清空，监听与武装关闭。沿用同轮 1b5822a 代码归档，未重跑全套测试。未动臂、未开相机，纸、桶、光照及速度档不适用。下列时间为板端原始时间。

1. [环境](recovered-env.log) 中 hisi-i2c 驱动已绑定，SCL7/SDA7 已分配给 I²C-7。检查时 fuser 未显示总线占用。[arm-beacon 服务](recovered-service.log) 用于 UDP 公告，检查时未发现它持有总线设备。
2. 板端 16:00:24，venv-vision、Python 3.10.11、Arm_Lib 0.0.5。在 /tmp/safe_arm.lock 排他锁下直接调用一次 Arm_Device().Arm_get_hardversion()，[固件版本](recovered-firmware.log) 为 0.20，与 05 历史记录一致。
3. 板端 16:00:45，核验原归档 SHA-256，按原流程以 safe_arm.exclusive_lock 和 Arm.read() 连读两次。[两次结果](recovered-joints.log) 均为 [90, 183, -6, -3, 92, -3] 度，无 OSError，内核摘录未见新增地址无应答。仅确认本轮通信恢复，无法确定之前的故障原因或长期稳定性。
4. J2、J3、J4、J6 回读超出 arm_limits.json 的课程标称范围，未确认实际机械角度。前四轴不满足 gesture_view 的 [90, 60, 80, 40] 度及 ±4 度容差，pose_gate 两次均为 false。已停止操作，待现场核实姿态与读数，语3 现场验收未完成。
