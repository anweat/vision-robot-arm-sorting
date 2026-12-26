# 板1 双端复测 · 2026-12-17

按 [整理分支 55 §4.1](https://github.com/Yu-717/vision-robot-arm-sorting/blob/0fec06c/docs/current/55-剩余整理任务与分工.md#L108-L115) 执行。两端使用 [0c7ea2339175db4c88db3f67e6a284e667502e8e](https://github.com/Yu-717/vision-robot-arm-sorting/commit/0c7ea2339175db4c88db3f67e6a284e667502e8e)。后续 0fec06c 只改文档。Python 3.12.10、NumPy 1.26.4、OpenCV 4.11.0.86（Atlas headless）、ONNX Runtime 1.32.0。Atlas 在 /tmp 独立目录运行，无部署、调参、拍照、抓取或舵机写入。纸、桶和光照沿用录制场景，速度档不适用。

## 前置测试

在代码根目录执行 `python app/run_offline_tests.py`，用外部 sitecustomize 记录 unittest 的 addSkip 名称并转调原方法。两端 app/tests 499 项、dev/tests 131 项，均无失败或错误。Windows 跳过 9 项，Atlas 跳过 8 项，开发套件两端都没有跳过。Windows 日志保留本机 HTTP 连接重置异常，未记入 unittest 失败或错误。已将用户目录替换为 %USERPROFILE%。仿真麦克风隔离缺陷修复后板侧通过。日志末尾的 1 条警告由 test_damaged_lines_are_reported_and_fail_cli 主动注入损坏 JSON 触发。

- [Windows 日志](win-skip.log) 和 [Atlas 日志](r17-offline.log) 及 [跳过项](skips.json)。双方均缺 6 项依赖的 data/captures 帧。Windows 另缺 /proc 和 POSIX fcntl，Atlas 另跳过 Windows 盘符及需要 Node 的前端几何核对。
- [运行环境](r17-runner.log) 和 [第二轮环境](r17-stage2.log)。板侧 ONNX Runtime 报 CPU 厂商未知，版本可读取。回放使用已固化检测，不调用模型。

## 核对与复现

按 [manifest](https://github.com/Yu-717/vision-robot-arm-sorting/blob/0c7ea23/records/hardware-tests/2026-12-14-board1-frozen/manifest.json) 在 inputs 下以 slug 建目录，放入 scan 中的 JPG 和可选 bin_views.json，以及 frozen 指向的 views.json。核过 8 份 views.json 的 SHA-256 和逐帧 JPG 字节。按目录名排序传入 8 组，ARM_MAP、ARM_APP 未设，OPENBLAS_NUM_THREADS 与 OMP_NUM_THREADS 均为 1。每次启动独立进程，Windows 用 Python 展开路径。

```bash
python dev/tools/solve_replay.py --out first.json ../inputs/*/
python dev/tools/solve_replay.py --out second.json ../inputs/*/
python dev/tools/solve_replay.py --compare records/hardware-tests/2026-12-14-board1-frozen/results-host.json second.json
python dev/tools/solve_replay.py --compare windows2.json r17-atlas2.json
```

两端各跑两次，取第二次。8 组无回放错误，地图哈希 8/8 相同，位置、朝向、各步关节最大差均为 0，低于 2 mm、2° 和 0.1° 的上限。26 条规划中 22 条可行，受限观察组仅 2/6，与基线一致。 双端 [第二轮比较](compare.log) 退出码 0。首轮见 [Windows](windows1.json)、[Atlas](r17-board.json)，第二轮见 [Windows](windows2.json)、[Atlas](r17-atlas2.json)。另见 [板上重复性](r17-repeat.log) 和 [板侧对原基准](r17-compare2.log)。

Windows LAPTOP-MFA1PPBQ（22 逻辑核）和 Atlas 200I DK A2 davinci-mini（4 逻辑核）第二轮整机平均 CPU 使用率分别为 8.5% 和 26.22%。两机各自串行执行回放，主机首轮和第二轮期间板卡在跑前置测试。板侧计时期间仅保留 SSH 日志轮询，模型测试排在计时之后。未排除系统后台负载。 六阶段合计 Windows 59.395 s，Atlas 451.715 s。Atlas 多用 392.320 s，耗时为主机的 7.61 倍。 分组表见 [54 §11](../../../docs/current/54-主机与板卡两侧结构和接口设计.md)。[Windows 负载](windows-load.json) 和 [Atlas 负载](r17-atlas-load.json) 还记录进程墙钟时间，含启动开销。比较工具末列算的是主机除以板卡，本记录用板卡除以主机。

## 单独对照检测模型

逐张核对 71 张输入的 SHA-256。Windows ONNX 共 105 框，板侧 OM 共 105 框，按同类且 IoU ≥ 0.5 从高到低一一配对，匹配 105 对。全部匹配，最小 IoU 为 0.82576。配对框最大边界差 10 px，最大置信度差 0.023。 没有人工真值，无法据此判断准确率。采用 blocks4/v3，置信度 0.25，NMS IoU 0.5。板侧 OM 使用原有 venv-vision（OpenCV 4.10.0）和 Ascend SDK，仅用于推理对照，未混入上述回放。主机重新检测结果与全部 71 帧固化输出相同。原始结果带模型哈希、版本及逐帧检测耗时，含首次调用，不计入六阶段。

[ONNX](onnx.json) · [OM](r17-om.json) · [配对结果](model-diff.json) · [当次计时脚本](timing17.py) · [配对脚本](modeldiff17.py)。脚本保留当次相对目录，timing17.py 加 model 参数切换为检测模式。大文件在本地 data/board1-real-20261215 和 data/board1-1216。

## 范围

原 28 组缺少逐组名单。12 月 17 日收到的实机包中，历史日期范围内有 20 个 pipeline 主目录，仅 1 个与 12 月 10 日列出的 14 个 v2 名称相同。另有 44 组 11 月记录中第 6、7 条共用 view_06.jpg，回读不同且后者为补拍。未用这些记录替换正式输入。板2、板4 的实机验收仍待现场完成。参3 与板4 部署须用 OpenCV ≥ 4.7，当前锁定 4.11.0.86，换版本须重跑板1。
