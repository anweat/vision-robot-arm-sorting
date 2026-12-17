# 语3 专用平视等待位回放 · 2026-12-17

Windows，Python 3.12.10，基于 Yu-717/f1-dual 的 0fec06c。选择 55 §4.6 允许的专用等待姿态。没有运行真实机械臂、部署服务、修改现场参数或采集新图。纸、桶、光照沿用录制场景，速度档不适用。

## 输入和复现

从 [板3 Atlas 记录](https://github.com/Liuzy0685/vision-robot-arm-sorting/blob/1d9b703/records/hardware-tests/2026-12-17-board3-gesture/out-gesture.json) 取每帧原始分类和置信度。无手样本按路径在 12 月 17 日实机包 scan-pack.zip 中查找 views.json，校验每张 JPG 的 SHA-256，并要求每张只对应一条 readback。正样本来自板上 model-smoke/captures，没有同步关节记录。[精简输入](input.json) 中正样本 readback 为 null。未上传人物图像。

在仓库根目录运行以下命令。回放只使用本地文件和模拟客户端。

```bash
python app/run_offline_tests.py test_gesture_wait.py
python records/hardware-tests/2026-12-17-gesture-wait/replay.py
python app/run_offline_tests.py
```

## 结果

[逐图记录](replay.log)。在原始输出上单独比较两个阈值，0.60 下有 10/20 张无手背景过线，17/20 张有手样本正确过线。提高到 0.90 仍有 5/20 张背景过线，正确过线降至 6/20。保留原 0.60、连续 3 帧和现有回读容差。

- 无手组采用真实关节回读，时钟和静止状态模拟。20/20 均在平视等待范围外，0 次请求分类，0 次放行。这说明扫描背景被姿态检查拦住，不能推出平视位无人时也不会误判。
- 有手组模拟处于 gesture_view。分类第一名正确 19/20，正确且达阈值 17/20（85%）。以每类 5 张按文件名排序拼成模拟输入序列，OK、张掌、点赞满足连续条件，握拳超时。非连续录制片段不能用于估算实际响应率。
- 取帧前后均核对静止、回读有效期、错误状态及位姿。使用 arm_limits.json 中的 gesture_view 和 4° 容差，前四轴目标为 90、60、80、40 度，后两轴保持现值。新帧必须晚于请求前的板端时间，重复帧、低置信度和姿态不符会打断连续计数。流程超时取消抓取。
- 仍需现场核对平视位无人、不同操作员、有手转无手和手势序列中断的实际表现。离开平视位后监听不会识别手势，保留独立停止入口。未建立真正的手部检测器。

## 回归记录

- [初次运行](first.log) 共 636 项，0 失败、1 错误、9 跳过。test_unknown_paths_still_404 请求 /api/voice2 时 Windows 报 10053，未收到 HTTP 状态码。[该用例单独重复 30 次](http.log) 均通过。未修改该接口或放宽断言，原因尚未确定。
- 新增监听中断和超时取消抓取用例后，[最终运行](tests.log) 共 638 项，app/tests 507 项跳过 9 项，dev/tests 131 项全过。0 失败、0 错误。仍有两条本机 HTTP 连接重置 10054，已保留。日志中的本地路径前缀已替换。
- 使用 Git 索引导出的代码副本，在 Windows 恢复 app/data 到 data 的目录联接。文档链接、两处前端脚本语法及 git diff --check 均通过。

## 2026-12-17 Atlas 上板前置核对

- 板卡 Atlas 200I DK A2，1b5822a 独立临时目录，Python 3.12.10。运行 `python app/run_offline_tests.py`，app/tests 507 项、跳过 8 项，dev/tests 131 项全部通过。[638 项日志](atlas-offline.log) 中 fail=0、err=0。
- 现场确认机械臂静止、夹爪空、周围清空、监听和武装均关闭。沿用板上 venv-vision，在 safe_arm.exclusive_lock 内按原配置调用 Arm.read()。首轮六轴回读均为 null，[首次读数](atlas-readback.json) 无法确认平视位。按 05 安全边界停止后续硬件操作。根因未知。
- 本次未打开相机，未发出运动指令。纸、桶、光照、速度档不适用。现场无人及手势序列仍未验收。

## 2026-12-17 重连复查

同一台 Atlas（davinci-mini），SSH 恢复后重新在隔离目录校验 1b5822a 归档和三份环境包。运行 `python app/run_offline_tests.py`，结果为 [638 项，失败 0、错误 0、跳过 8](reconnect-offline.log)。现场重新确认机械臂静止、夹爪空、周围清空、监听和武装关闭。纸、桶、光照和速度档不适用。

[只读复查日志](reconnect-readback.log) 保留板端原始时间戳。设备节点 /dev/i2c-7 存在，检查时 fuser 未显示占用。使用 venv-vision 的 Arm_Lib 0.0.5（总线 7，地址 0x15），在 safe_arm.exclusive_lock 内调用一次 Arm.read()，用 sys.settrace 统计读取过程中捕获的 OSError。六轴仍全为 null，等待位判定为 false。Arm_serial_servo_read 捕获 60 次、raw_angle 捕获 126 次 Errno 5，计数含内部重试。read_exit=0 只说明诊断脚本执行结束，关节回读未通过。

已停止硬件操作，未开相机、未动臂、未改配置。需先排查控制板供电与 I²C 通信，现有证据无法确定具体故障。恢复有效回读后再核对等待位，现场手势验收仍待做。
