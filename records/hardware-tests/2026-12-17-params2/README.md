# 参2 参数读取改造后 Atlas 复测

2026-12-17，Atlas 200I DK A2（davinci-mini）。按 55 §4.1 和参2交接复用板1正式固化批次。隔离目录下使用 Python 3.12.10、NumPy 1.26.4、OpenCV headless 4.11.0.86、ONNX Runtime 1.32.0。未部署、未调参、未移动机械臂。纸、桶和光照沿用录制场景，速度档不适用。

- 改前取同一块板上 [0c7ea23](https://github.com/Yu-717/vision-robot-arm-sorting/commit/0c7ea2339175db4c88db3f67e6a284e667502e8e) 的[板1第二轮输出](../2026-12-17-board1/r17-atlas2.json)，SHA-256 为 `e23008cc2e725c4c600f39ff144c1c6313636314763cd090e3db411c919837aa`。
- 改后为 [407a5be](https://github.com/Yu-717/vision-robot-arm-sorting/commit/407a5beb68cedb39127746251093a438079d8c3c)。从干净归档重建，核对 2288 个文件、8 份固化 views.json 的 SHA-256 及逐帧 JPG 字节。[校验记录](input-check.txt)和[运行环境](runner.log)。未设 ARM_MAP、ARM_PLANNING_TUNING、COLL_DEBUG、GRASP_DEBUG，未放入现场 lab.json。OPENBLAS_NUM_THREADS 与 OMP_NUM_THREADS 设为 1。
- 在代码根目录按板1清单准备 data/board1-frozen/，将改前输出复制为 data/board-before-params.json，依次执行下列命令。

```bash
python app/run_offline_tests.py
python dev/tools/solve_replay.py --out data/board-after-params.json data/board1-frozen/*/
python dev/tools/solve_replay.py --compare data/board-before-params.json data/board-after-params.json
```

[前置测试](offline.log) 共 630 项，app/tests 499 项中 8 项跳过，dev/tests 131 项全部通过，fail=0、err=0。[板侧回放](replay.log) 共 8 组，未出现回放错误。[改后原始输出](board-after-params.json) 与改前逐组比较，除 took_s 外所有组内字段相同，地图哈希 8/8 相同，规划可行 22/26，受限观察组保持 2/6。

[比较日志](compare.log) 和[退出码](exit.txt) 确认最大位置差 0 mm、朝向差 0°、关节差 0°，退出码 0。顶层 map 字段从 null 变为 map_a4_v4，旧工具记录环境变量，新工具记录实际生效的地图名。结论只适用于默认参数和这 8 组输入。参3 现场配置保护和部署核对尚未执行。
