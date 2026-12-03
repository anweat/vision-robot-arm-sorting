"""SP1/SP5: reconcile execution clocks and summarize phase shares without inventing old timings.

python dev/tools/timing_stats.py <session directory> --json report.json
Shares describe measured log spans only; simulator runs do not decide whether to move board computation.
"""
from __future__ import annotations
import argparse
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from offline_logs import files, read, number, write_json


def error(total, parts):
    return abs(total - sum(parts)) / total if number(total) and total > 0 else None


def analyze(inputs):
    execution, warnings, unknown = [], [], 0
    phases = defaultdict(float)
    plan_failures = []
    for p in files(inputs, 'execution.jsonl'):
        rows, problems = read(p); warnings.extend(problems)
        for row in rows:
            if row.get('event') != 'step':
                continue
            timing = row.get('timing')
            if not timing:
                if not row.get('timing_run'):
                    unknown += 1
                continue
            keys = ('total_s', 'command_rpc_s', 'readback_rpc_s', 'other_s', 'resend_count')
            if not isinstance(timing, dict) or any(not number(timing.get(k)) or timing[k] < 0 for k in keys):
                unknown += 1
                warnings.append(f'{p}: step {row.get("i")}: invalid/incomplete timing')
                continue
            parts = [timing[k] for k in ('command_rpc_s', 'readback_rpc_s', 'other_s')]
            mismatch = error(timing['total_s'], parts)
            controller = []
            for call in timing.get('controller') or []:
                parts = [call['other_s']] + [s[k] for s in call['segments'] for k in ('send_s', 'wait_s', 'readback_s')]
                controller.append(error(call['total_s'], parts))
            execution.append(dict(file=str(p), step=row.get('i'), name=row.get('name'), phase=row.get('plan'),
                                  total_s=timing['total_s'], parts_error_fraction=mismatch,
                                  controller_errors=controller, segment_count=timing.get('segment_count'),
                                  speed_deg_s=timing.get('speed_deg_s'), resend_count=timing['resend_count']))
    # Phase logs are separate from execution rows: adding both would double-count execution.
    roots = [Path(v) for v in inputs if Path(v).is_dir()]
    phase_files = sorted({p.resolve() for root in roots for p in root.rglob('flow.jsonl')})
    for p in phase_files:
        rows, problems = read(p); warnings.extend(problems)
        for row in rows:
            if row.get('event') == 'phase_timing':
                phases[row['phase']] += row['seconds']
                if row['phase'] == 'plan' and not row['ok']:
                    plan_failures.append(dict(file=str(p), seconds=row['seconds'], details=row.get('details')))
    total = sum(phases.values())
    ratios = {k: v / total for k, v in phases.items()} if total else {}
    all_errors = [r['parts_error_fraction'] for r in execution]
    all_errors += [e for r in execution for e in r['controller_errors']]
    return dict(rows=execution, warnings=warnings, missing_timing_steps=unknown,
                reconciled=bool(all_errors) and all(e is not None and e <= .05 for e in all_errors) and not unknown and not warnings,
                max_error_fraction=max((e for e in all_errors if e is not None), default=None),
                phase_seconds=dict(phases), phase_shares=ratios, failed_plans=plan_failures,
                board_migration_decision=None,
                note='Measured phase spans only, not unlogged whole-session time. Board decision needs a complete real-board round.')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('inputs', nargs='+')
    ap.add_argument('--json', type=Path)
    a = ap.parse_args(argv)
    try:
        report = analyze(a.inputs)
    except (OSError, ValueError) as e:
        ap.error(str(e))
    print('reconciled:', report['reconciled'], 'max error:', report['max_error_fraction'],
          'missing:', report['missing_timing_steps'], 'phases:', report['phase_seconds'])
    if a.json:
        write_json(a.json, report)
    return 0 if report['reconciled'] and not report['warnings'] else 1


if __name__ == '__main__':
    sys.exit(main())
