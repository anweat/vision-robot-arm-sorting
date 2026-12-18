# 语1 板侧 WAV 转写 · 2026-12-17

Atlas 200I DK A2，davinci-mini，应用 [324bf5a](https://github.com/Liuzy0685/vision-robot-arm-sorting/commit/324bf5a7d3db238621c3f5cdad57eef5d8debd27)。在临时目录运行。未部署服务、采集现场音频、移动机械臂或修改配置。纸、桶、光照和速度档不适用。

[离线测试日志](out-preflight.log) · [识别结果、文件哈希和耗时](out-speech.json) · [WeNet 日志](out-asr.log) · [复测脚本](speech.py)

1. 在代码根目录用板1独立 Python 3.12.10 执行 `python app/run_offline_tests.py`。app/tests 504 项跳过 8 项，dev/tests 131 项全部通过，合计 fail=0 err=0。
2. 使用硬件测试夹具中的回环 HTTP 服务和真实 Client.transcribe 上传 WAV。保留仿真臂、静态图片和禁用的麦克风，转写使用真实 WeNet 和 Ascend NPU。模型目录先指向空目录，接口报 unavailable，info 与 frame 仍可用。恢复真实模型目录后在同一服务转写两次。
3. 课程 sample.wav 是 48 kHz 单声道 16 位、10.24 秒，使用 torchaudio 在内存重采样到接口规定的 16 kHz。原文件未修改。两次结果均与 [2026-11-19 参考文字](../2026-11-19-asr-gesture.json) 逐字相同。模型和样例哈希在 JSON 中。

复现时在当前目录的 code/ 放置固定提交，恢复 app/data 到 ../data 的链接，在 code/data/models/wenet_asr/ 准备 offline_encoder.om、vocab.txt、model.py 和 sample.wav。脚本只监听本机随机端口。

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/root/arm-app/venv-vision/bin/python -B speech.py
```

接口边界和耗时见 [15 接口文档](../../../docs/current/15-接口文档.md)。保留运行时关于 input_para_type_list 属性被忽略的诊断。该日志未导致本次识别失败。未验证真实麦克风录音和连续语音指令。
