"""离线跑两套测试：先把控制台地址钉死到死端口，绝不碰硬件。

    python app/run_offline_tests.py              # app/tests 和 dev/tests 都跑
    python app/run_offline_tests.py test_bins*   # 只跑匹配的文件
    python app/run_offline_tests.py test_*.py    # 同默认

按本文件的位置找目录，换机器不用改路径（文档 55 仓3）。`console_step.BASE` 指向 127.0.0.1:9：
真控制台不存在，任何漏网的下发都会立刻失败，不会动臂。
"""
import sys
import unittest
from pathlib import Path

APP = Path(__file__).resolve().parent
ROOT = APP.parent
sys.path.insert(0, str(APP / "src" / "tools"))
sys.path.insert(0, str(APP / "src"))

try:
    import console_step as CS                       # noqa: E402
    CS.BASE = "http://127.0.0.1:9"
except ImportError as exc:                          # 旧工具已经移走时不影响跑测试
    print(f"console_step 未加载（{exc}）；仍按死端口跑测试")

pattern = sys.argv[1] if len(sys.argv) > 1 else "test_*.py"
if pattern == "all":
    pattern = "test_*.py"


def run(folder: Path):
    if not folder.is_dir():
        print(f"\n== {folder} 不存在，跳过 ==")
        return None
    print(f"\n== {folder.relative_to(ROOT)}  pattern={pattern} ==", flush=True)
    suite = unittest.TestLoader().discover(str(folder), pattern=pattern)
    return unittest.TextTestRunner(verbosity=1).run(suite)


totals = dict(tests=0, fail=0, err=0, skip=0)
ran = 0
for folder in (APP / "tests", ROOT / "dev" / "tests"):
    result = run(folder)
    if result is None:
        continue
    ran += 1
    totals["tests"] += result.testsRun
    totals["fail"] += len(result.failures)
    totals["err"] += len(result.errors)
    totals["skip"] += len(result.skipped)

if not ran:
    print("没有跑任何套件：检查 app/tests、dev/tests 是否在")
    sys.exit(2)
print(f"\nran={totals['tests']} fail={totals['fail']} err={totals['err']} skip={totals['skip']}")
sys.exit(0 if totals["fail"] == 0 and totals["err"] == 0 else 1)
