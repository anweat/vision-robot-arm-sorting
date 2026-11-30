"""Reproduce both planning attempts on the exact saved input; no console connection."""
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'app/src'))
from flow import stages as ST
from flow.session import FlowSession

task = json.loads((HERE / 'exact-source-task.json').read_text(encoding='utf-8'))
task.setdefault('tuning', {}).setdefault('search', {}).setdefault('fine_retry', {})['enabled'] = True
sess = FlowSession(ROOT / 'data/reproduce-plan-stack/exact')
result = ST.plan(sess, task, HERE / 'runs/unstack-exact-replay/collision_map.json')
print('ok:', result['ok'], 'attempts:', [(a['search'], a['ok']) for a in result.get('planning_attempts', [])])
sys.exit(0 if result['ok'] else 1)
