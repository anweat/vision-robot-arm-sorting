# 板4 第 3 次整轮启动（未通过）

2026-12-22 · Atlas 200I DK A2 · `63009a2` · `map_a4_v4` · `bins_acrylic_v2_pair` · 脚本速度 20°/s。光照未量化。

板端会话 `/root/arm-app/data/flow/board4-full-run3-205217`。2026-12-23 取回 [事件流](flow.jsonl) 和 [流程结果](flow_result.json)。

总耗时 455.7 秒，投放 2 块，报警 1 次。黄块[首次规划](blocks.1/b1/plan.json)的 J5 为 135.5°，空抓后[重规划](blocks.2/b1/plan.json)为 253.5°。流程结束时仍有报警，末次复核失败。

下表按事件时间戳配对，重试段可能包含子步骤，不能直接累加。

|步骤|对象|秒|结果|现场记录|
|---|---|---:|---|---|
|scan||53.858|done|找到 3 块、2 个桶；4 处只被不到 3 个视角看到、无贴纸，按扫描噪声去掉（b4,b5,b6,b7）|
|plan|b1|8.947|ok|11 步，去 bin3|
|grasp|b1|11.329|done|抓取 5 步完成|
|check|b1|0.003|empty|空爪（读回 132.0°）|
|back_off|b1|5.415|done|已张爪退回观察位|
|scan|b1|57.409|done|找到 7 块、2 个桶|
|relocate|b1|0.000|found|b1 偏移 2.2 cm|
|plan|b1|13.153|ok|11 步，去 bin3（抓取贴边；放置贴边）|
|grasp|b1|0.467|failed|RemoteError: [limit] 计划被拒绝，未发送任何指令：servo 5: target 177 outside course limit [90.0, 175.0]|
|back_off|b1|1.330|failed|退回失败：[limit] 计划被拒绝，未发送任何指令：servo 5: target 177 outside course limit [90.0, 175.0]|
|back_off|b1|1.331|failed|退回失败：[limit] 计划被拒绝，未发送任何指令：servo 5: target 177 outside course limit [90.0, 175.0]|
|plan|b2|11.682|ok|11 步，去 bin3（抓取贴边；放置贴边）|
|grasp|b2|11.817|done|抓取 5 步完成|
|check|b2|0.003|empty|空爪（读回 132.0°）|
|back_off|b2|6.688|done|已张爪退回观察位|
|scan|b2|58.462|done|找到 6 块、2 个桶|
|relocate|b2|0.001|found|b2 偏移 0.3 cm|
|plan|b2|13.835|ok|11 步，去 bin3（抓取贴边；放置贴边）|
|grasp|b2|11.325|done|抓取 5 步完成|
|check|b2|0.003|empty|空爪（读回 132.0°）|
|back_off|b2|6.534|done|已张爪退回观察位|
|scan|b2|57.118|done|找到 7 块、2 个桶|
|relocate|b2|0.001|found|b2 偏移 0.2 cm|
|plan|b2|11.305|ok|11 步，去 bin3（抓取贴边；放置贴边）|
|grasp|b2|11.500|done|抓取 5 步完成|
|check|b2|0.001|holding|夹住（读回 129.0°）|
|place|b2|19.989|done|已放到 bin3|
|plan|b3|9.155|ok|11 步，去 bin2|
|grasp|b3|14.269|done|抓取 5 步完成|
|check|b3|0.001|holding|夹住（读回 130.0°）|
|place|b3|17.654|done|已放到 bin2|
|scan||41.042|done|找到 5 块、2 个桶|
|verify||0.001|mismatch|仍在桌上：b3；被碰动或不见：b1；桌上 3 → 5 块（放走 2，跳过 0，预期 1）|
