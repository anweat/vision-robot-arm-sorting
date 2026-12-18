# 板3 分段计时记录

2026-12-17，Atlas 200I DK A2，davinci-mini，应用代码 0c7ea23。仅使用 8 张录制 JPG，纸、桶、光照沿用录制条件，速度档不适用。没有动臂、打开摄像头或修改现场配置。

[原始输出](profile.log) · [64 条分段计时及模型、源码、输入的 SHA-256](profile.json) · [实跑脚本](profile17.py) · [结论](../../../docs/current/2026-12-15-板3预处理初测.md)

复现时在板卡独立目录中放置 profile17.py、固定提交的 code/、板1 固化的 inputs/，沿用板上原有模型和 SDK。每组按文件名排序取第一张 JPG。两个模型各预热 3 次，验证分段调用与 detect 输出相同后，每图各 4 次交替计时。耗时不含载图、加载模型、预热及校验。infer 包含同步调用和数据传输。未与板1计时并行。

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/root/arm-app/venv-vision/bin/python -B profile17.py
```
