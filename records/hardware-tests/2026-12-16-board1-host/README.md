# 2026-12-16 板1 Windows 主机复测

测试版本为 [Yu-717 的 0c7ea23](https://github.com/Yu-717/vision-robot-arm-sorting/commit/0c7ea2339175db4c88db3f67e6a284e667502e8e)。板卡未连接，未动臂。使用 8 组正式固化输入，71 个视角、105 个检测框，采集条件沿用各录制源。原 28 组只作历史记录。

1. 从固定提交导出代码，Windows 用目录联接还原 app/data 指向 ../data。执行 `python app/run_offline_tests.py`。[测试日志](offline.log) 保留了两次本机 HTTP 请求读取时的连接重置，汇总 630 项，0 失败、0 错误、9 跳过。应用 499 项，开发 131 项。主机名及用户路径已脱敏。
2. 对照 [manifest](https://github.com/Yu-717/vision-robot-arm-sorting/blob/0c7ea2339175db4c88db3f67e6a284e667502e8e/records/hardware-tests/2026-12-14-board1-frozen/manifest.json) 核对固化 views.json 哈希及 JPG，运行 `python dev/tools/solve_replay.py --out host.json <按目录名排序的8个目录>`。[回放日志](replay.log) 和 [输出](host.json)。
3. 执行 `python dev/tools/solve_replay.py --compare records/hardware-tests/2026-12-14-board1-frozen/results-host.json host.json`。[比较日志](compare.log) 和 [环境及阶段合计](summary.json)。退出码 0，逐组无异常，地图哈希 8/8，规划可行 22/26。运行期间另有测试负载，耗时只用于追溯。

本机原文件在 data/board1-1216/。接板后在隔离环境核对相同依赖，重跑 630 项并记录跳过项，再按同一输入运行回放和比对。部署环境 OpenCV 至少 4.7，锁定 4.11.0.86，切换版本需重新比对。此前板侧 861f065 的失败记录保留，尚无新提交板测结果。
