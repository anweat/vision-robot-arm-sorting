"""doc 55 归3：`app/src/flow/` 不再依赖旧管线（pipeline/、tasks/console_grasp.py、tools/console_step.py）。

两件事各测一次：

1. 源码里没有指向旧模块的 import（静态，逐个 .py 看）；
2. 把 flow 的全部模块在一个干净进程里导入，旧模块一个也不该被带进来。
   用子进程，是因为同一进程里别的测试可能已经导入过它们。
"""
import re
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FLOW = ROOT / "src" / "flow"
OLD = ("pipeline", "console_grasp", "console_step", "field_scan", "teleop", "scramble", "sort_blocks")
IMPORT = re.compile(r"^\s*(?:from|import)\s+([A-Za-z_][\w.]*)")


class FlowImportsTest(unittest.TestCase):
    def test_sources_do_not_import_the_old_pipeline(self):
        bad = []
        for path in sorted(FLOW.glob("*.py")):
            for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
                match = IMPORT.match(line)
                if match and match.group(1).split(".")[0] in OLD + ("run",):
                    bad.append(f"{path.relative_to(ROOT)}:{number}: {line.strip()}")
        self.assertEqual(bad, [], "flow 里还有旧管线引用：\n" + "\n".join(bad))

    def test_importing_the_flow_brings_in_no_old_module(self):
        code = (
            "import sys; sys.path.insert(0, %r)\n"
            "import flow.orchestrator, flow.cli, flow.observe, flow.execute, flow.stack_order\n"
            "print([m for m in %r if m in sys.modules])\n" % (str(ROOT / "src"), OLD)
        )
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=str(ROOT))
        self.assertEqual(out.returncode, 0, out.stderr[-2000:])
        self.assertEqual(out.stdout.strip(), "[]", out.stdout)


if __name__ == "__main__":
    unittest.main()
