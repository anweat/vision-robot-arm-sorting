# 板4 第 1 次整轮启动（未通过）

2026-12-22 · Atlas 200I DK A2 · `63009a2` · `map_a4_v4` · `bins_acrylic_v2_pair` · 脚本速度 20°/s。光照未量化。

板端会话 `/root/arm-app/data/flow/board4-full-run-202514`。2026-12-23 取回 [事件流](flow.jsonl) 和 [流程结果](flow_result.json)。

总耗时 109.5 秒，投放 1 块，报警 1 次。红块的[规划](blocks/b1/plan.json)给出 J5 259°，硬件拒绝超限指令。

下表按事件时间戳配对，重试段可能包含子步骤，不能直接累加。

|步骤|对象|秒|结果|现场记录|
|---|---|---:|---|---|
|scan||54.544|done|找到 3 块、2 个桶；4 处只被不到 3 个视角看到、无贴纸，按扫描噪声去掉（b4,b5,b6,b7）|
|plan|b2|8.671|ok|11 步，去 bin2|
|grasp|b2|17.534|done|抓取 5 步完成|
|check|b2|0.001|holding|夹住（读回 129.0°）|
|place|b2|22.190|done|已放到 bin2|
|plan|b1|5.992|ok|11 步，去 bin3|
|grasp|b1|0.572|failed|RemoteError: [limit] 计划被拒绝，未发送任何指令：servo 5: target 179 outside course limit [90.0, 175.0]|
