# 板1 前置测试与扫描盘点

2026-12-15，Atlas 200I DK A2，Ubuntu 22.04.2 aarch64。使用 [Yu-717 固定提交](https://github.com/Yu-717/vision-robot-arm-sorting/commit/861f065dbb4ded1955da28e09467744934d8f755) 导出完整代码。原系统 OpenCV 4.5.4 缺少 ArUco 接口，隔离环境使用 Python 3.12.10、NumPy 1.26.4、OpenCV headless 4.11.0.86、SciPy 1.17.1、PyYAML 6.0.4。

在隔离环境的代码根目录运行 `python app/run_offline_tests.py`。前两次打包遗漏脚本或样例，均中断。完整包的结果见 [日志](offline-tests-board.log)、[退出码](execution-status.json) 和 [汇总](status.json)。失败用例在有录音设备的板上请求了 1 秒录音，未保存 WAV。复测前应先让仿真服务隔离真实麦克风。未动臂，纸、桶、光照、速度档不适用。

- inventory.json、all-scans.json、expanded-scan-search.json 记录扫描目录、视角和原始文件摘要。已省略无关目录列表。
- runtime-probe.json、setup-result.json、runtime-artifacts.json、complete-repository-result.json 记录环境、上传包哈希及解包校验。
- py31210-local-reproduction.json 和 py31210-compare.log 是 12 月 14 日 Windows 主机复现记录。按[固定清单](https://github.com/Yu-717/vision-robot-arm-sorting/blob/861f065dbb4ded1955da28e09467744934d8f755/records/hardware-tests/2026-12-14-board1-frozen/manifest.json)将每组原图与固化 views.json 放进同名 slug 目录，使用 `python dev/tools/solve_replay.py --out local.json <逐组目录>`，再执行 `python dev/tools/solve_replay.py --compare records/hardware-tests/2026-12-14-board1-frozen/results-host.json local.json`。

大包与临时日志留在测试工作树 data/board1-real-20261215/，本机回放在 data/board1-local-20261214/。板上临时位置为 /tmp/board1-861f065-20261215/。
