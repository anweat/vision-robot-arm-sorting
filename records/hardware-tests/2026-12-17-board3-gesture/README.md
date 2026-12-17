# 板3 手势样本 · 2026-12-17

Atlas 200I DK A2，davinci-mini，应用版本 [324bf5a](https://github.com/Liuzy0685/vision-robot-arm-sorting/commit/324bf5a7d3db238621c3f5cdad57eef5d8debd27)，与 0c7ea23 的手势路径相同。先运行离线测试 635 项，0 失败、0 错误、跳过 8 项。[前置日志](https://github.com/anweat/vision-robot-arm-sorting/pull/19)随语1记录提交。真实 NPU 运行 HRNet，未接入动作执行器。沿用录制时的光照和场景，未重新布置纸或桶，速度档不适用。

- [40 行明细](samples.csv)、[模型哈希、逐图四类概率及框](out-gesture.json)、[运行日志](out-hand.log)、[实测脚本](hrnet.py)、[背景清单](candidates.json)。逐项检查 SHA-256，40 张互不重复。
- 正样本来自板上 /root/model-smoke/captures，按四类目录分别排序，避开首尾约 10%，等距取 5 张。负样本来自本机 robot-arm-scan-data-2026-12-17/scan-pack.zip 中 20 个不同扫描目录，包含桌面、地图、物块及周边环境。人工核对缩略图，按画面标注。历史手势属于同一录制环境，不能据此估计新用户的准确率。
- 实测使用硬件服务 models.gesture 的中央 80% 取景，原配置阈值 0.6、连续 3 帧。这里只测独立图片，未伪造连续帧。结果与结论见 [板3 记录](../../../docs/current/2026-12-15-板3预处理初测.md)。带人像原图保留在板上，背景原包留本机。

在独立工作目录的 code/ 放固定提交及本地模型 code/data/models/gesture_hrnet/hrnet.om，按清单顺序从压缩包取 JPG 原字节，保存为 background/00.jpg 到 19.jpg。将 candidates.json 复制为 gs-candidates.json。脚本会在本机生成手势核对缩略图，不要提交图片。

```bash
source /usr/local/Ascend/ascend-toolkit/set_env.sh
/root/arm-app/venv-vision/bin/python -B hrnet.py /root/model-smoke/captures
```
