# 板3 CPU 预处理初测

[逐次计时与环境](board3-preprocess-preliminary.json) 来自 2026-12-15 Atlas 200I DK A2 原系统 Python 3.10.6、NumPy 1.21.5、OpenCV 4.5.4。源码取自 [861f065](https://github.com/Yu-717/vision-robot-arm-sorting/commit/861f065dbb4ded1955da28e09467744934d8f755)。板上同时在运行离线测试。

在板上执行 `python3 probe_preprocess_remote.py` 的等价脚本内容。用固定 8 组输入目录递归遍历到的首张 JPG，读取 640×480 BGR 图。未记录具体帧名，复测时应补记哈希。先调用 official_garbage.letterbox，再对同一张填充图反转通道、转 CHW、按指定精度生成连续数组并除以 255。每项预热 2 次，使用 perf_counter 独立计时 10 次。原脚本保留于本机 data/board1-real-20261215/。无现场拍摄或动作，纸、桶、光照、速度档不适用。

未加载模型，未调用 NPU，未计解码和 NMS。诊断路径未用于生产，也未检查数值等价性。详见[初测记录](../../../docs/current/2026-12-15-板3预处理初测.md)。

## 分段计时准备

[计时脚本](../../../dev/scripts/board3_profile.py) 从每个固化目录按文件名取第一张 JPG。[主机检查](host-check.json) 保存本次 8 张图的哈希及模型和源码摘要。此批次用于后续分段测量，不能据此推断上次单帧初测选中了哪一张。

设置环境变量 `BOARD3_REPO` 指向检出的 Yu-717 固定提交 861f065 根目录，`BOARD3_INPUTS` 指向已拼好的 8 个扫描目录的父目录。默认分别为脚本所在仓库和该仓库的 data/board1-frozen。准备好 NumPy、OpenCV，主机还需 onnxruntime。

- 主机运行 `python dev/scripts/board3_profile.py --check-host`。Windows 上 8 张图的 blocks4 ONNX 检测结果与原函数一致。官方模型使用固定模拟输出，已比对输入张量及解码结果，未验证 OM 推理。
- 板上加载 Ascend 环境后，用装有 ais_bench 的解释器运行 `python dev/scripts/board3_profile.py`。只读取录制图与模型。每个模型先预热 3 次，再逐帧对照原函数。通过后交替执行 4 轮，每模型 32 次。输出 BOARD3_JSON 行，包含输入摘要、负载、逐次耗时和各段中位数。infer_ms 包含 InferSession 调用及数据传输，total_ms 不含文件读取、模型加载和预热。

本机检查不计入板卡测量。实际计时前核对代码、图片与模型版本，保留原始输出。
