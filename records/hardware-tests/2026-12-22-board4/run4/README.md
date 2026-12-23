# 板4 整轮第4次（未通过）

2026-12-22 · davinci-mini · 硬件服务 63009a2 · map_a4_v4 · bins_acrylic_v2_pair · 两桶已清空 · 现场光照未量化。
板端 /root/arm-app/data/flow/board4-full-run4-2136。以 sort.yaml 运行，临时 guarded.py 使用6视角障碍检查，未做近看补拍，逐次抓取前检查关节限位。未修改产品代码。

201.4 秒，投放 0，跳过 1，流程报警计数 0。红块重规划 J5 263° 在下发前被拦截。本轮未到末次复核，叠放另测，不与 682 秒成功基线比较。

|步骤|对象|耗时（秒）|结果|说明|
|---|---|---:|---|---|
|scan||36.31|done|找到 3 块、2 个桶；3 处只被不到 3 个视角看到、无贴纸，按扫描噪声去掉（b4,b5,b6）|
|plan|b1|14.27|ok|11 步，去 bin3（抓取贴边；放置贴边）|
|grasp|b1|10.54|done|抓取 5 步完成|
|check|b1|0.00|empty|空爪（读回 132.0°）|
|back_off|b1|5.41|done|已张爪退回观察位|
|scan|b1|36.55|done|找到 7 块、2 个桶|
|relocate|b1|0.00|found|b1 偏移 1.4 cm|
|plan|b1|20.98|rejected|解算不通过：[full] grasp 0 (pitch 162 J5 179.5): place: [full] 0.0 cm up: pitch 162 J5 179.5: the fingers cannot open there without touching something (down to 38 mm)；[touching] grasp 0 (pitch 162 J5 179.5): place: [touching] 0.0 cm up: pitch 162 J5 179.5: no pose above the release (rises [0.052, 0.062, 0.072])|
|plan|b2|8.08|ok|10 步，去 bin3（抓取贴边；放置贴边；爪面未对正 16.2°，靠合爪扳正）|
|grasp|b2|11.68|done|抓取 5 步完成|
|check|b2|0.00|empty|空爪（读回 132.0°）|
|back_off|b2|6.55|done|已张爪退回观察位|
|scan|b2|36.30|done|找到 6 块、2 个桶|
|relocate|b2|0.00|found|b2 偏移 0.3 cm|
|plan|b2|14.68|ok|11 步，去 bin3|
|flow||201.40|failed|RuntimeError: unverified J5 263.0|

## 原始记录

[事件流](flow.jsonl) · [命令输出](actual.log) · [结果](flow_result.json) · [末次回读](end-state.json) · [临时检查脚本快照](guarded.py.txt)

现场确认两桶已空，运行前将[历史计数](counts-before.json)清零，[运行后计数](counts-after.json)仍为空。脚本快照仅供审阅，取消可执行扩展名。它在本次进程内替换扫描和抓取前检查，未使用默认的近看补拍。不能把这次拦截当成产品已修复。

| 物块 | 初次规划与执行 | 重扫与重规划 |
|---|---|---|
| 黄 b1 | [规划](blocks.1/b1/plan.json) J5 126°，[合爪](blocks.1/b1/grasp.json)和抬起均回读 J6 132°，判空 | 偏移 1.4 cm，[放置规划失败](blocks.2/b1/plan.json)，跳过 |
| 红 b2 | [规划](blocks.2/b2/plan.json) J5 92°，爪面偏差 16.2°，[合爪](blocks.2/b2/grasp.json)和抬起均回读 J6 132°，判空 | 偏移 0.3 cm，[新规划](blocks/b2/plan.json)返回 ok，但 J5 263° 未验证，抓取前终止 |
| 绿 b3 | 未执行 | 流程已终止 |

[初扫](scan_01/located.json)、[黄块空抓后](scan_02/located.json)、[红块空抓后](scan_03/located.json)各保留一份定位结果。扫描重新分配名称，跨扫描对照需同时核对位置与类别。红块的[事前独立规划](../logs/board4-plan2132.out)为 J5 112°，整轮使用了重扫后的场景。现有数据不足以单独判定空抓原因。
