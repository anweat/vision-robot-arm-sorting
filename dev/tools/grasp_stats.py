"""GR1: summarize preserved execution rows; unknown observations stay unknown.

python dev/tools/grasp_stats.py <execution.jsonl or directory> ... --json report.json
Optional --measurements accepts HT02 placement rows with verified=true and an evidence reference.
Reported grip states come from the recorded verdict, never from today's thresholds.
"""
from __future__ import annotations

import argparse
import json
import hashlib
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from offline_logs import distribution, files, number, read, write_json


def vector(value, n):
    return isinstance(value, list) and len(value) == n and all(number(v) for v in value)


def analyze(inputs, measurements=(), pattern='execution.jsonl'):
    attempts, offsets, warnings, evidence = [], [], [], []
    for p in files(inputs, pattern):
        rows, problems = read(p)
        warnings.extend(problems)
        evidence.append(dict(file=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
        pending, pick_rows, backend = None, [], None
        for row in rows:
            if row.get('event') == 'start':
                pending, pick_rows = None, []
                backend = row.get('backend')
            if row.get('event') != 'step':
                continue
            if row.get('plan') == 'pick':
                pick_rows.append(row)
                if row.get('name') == 'grip' or row.get('action') == 'grip':
                    if pending is not None:
                        pick_rows = [row]  # a second attempt without an approach cannot inherit the first's duration
                    pending = dict(file=str(p), step=row.get('i'), result=row.get('grip_result'),
                                   backend=backend, complete=False, pick_seconds=None)
                    attempts.append(pending)
                if pending is not None:
                    times = [r.get('seconds') for r in pick_rows]
                    pending['partial_pick_seconds'] = round(sum(t for t in times if number(t)), 6)
                    # A run excerpt must include its approach and lift to count a complete pick duration.
                    pending['complete'] = (row.get('name') == 'lift' and not row.get('problem')
                                           and any(str(r.get('name', '')).startswith('to hover') for r in pick_rows)
                                           and all(number(t) and t >= 0 for t in times))
                    if pending['complete']:
                        pending['pick_seconds'] = pending['partial_pick_seconds']
                        pending, pick_rows = None, []
            correction = row.get('correction') or {}
            if vector(correction.get('first'), 3):
                v = correction['first']
                offsets.append(dict(file=str(p), step=row.get('i'), error_mm=v,
                                    xy_mm=math.hypot(v[0], v[1]), source='readback held-block model; not a visual measurement'))
    observed = [a for a in attempts if a['backend'] != 'dry-run'
                and a['result'] in ('holding', 'empty', 'not_closed', 'skewed')]
    held = sum(a['result'] == 'holding' for a in observed)
    verified = [r for r in measurements if r.get('verified') is True and r.get('evidence')]
    landing = [1000 * math.dist(r['target_m'], r['measured_m']) for r in verified
               if vector(r.get('target_m'), 2) and vector(r.get('measured_m'), 2)]
    neighbours = [r['touched_neighbor'] for r in verified if type(r.get('touched_neighbor')) is bool]
    return dict(evidence=evidence, warnings=warnings, attempts=attempts,
                grip=dict(attempts=len(attempts), classified=len(observed), holding=held,
                          unknown=len(attempts) - len(observed), rate=None if not observed else held / len(observed),
                          note='Recorded verdicts only; holding does not prove a successful placement.'),
                finger_offset=dict(model_xy_mm=distribution([r['xy_mm'] for r in offsets]), rows=offsets,
                                   note='Readback/model proxy; no missing visual or physical offset is inferred.'),
                neighbour_contact=dict(observed=len(neighbours), touched=sum(neighbours),
                                       rate=sum(neighbours) / len(neighbours) if neighbours else None),
                landing_error_mm=distribution(landing),
                pick_seconds=distribution([a['pick_seconds'] for a in attempts if a['complete']]),
                incomplete_picks=sum(not a['complete'] for a in attempts),
                limits=['Partial source logs are not all experiment attempts.',
                        'No data is null, never zero. Dry-run verdicts are not measured grips.',
                        'Neighbour contacts and landings require verified measurement evidence.'])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('inputs', nargs='+')
    ap.add_argument('--measurements', type=Path)
    ap.add_argument('--pattern', default='execution.jsonl', help='directory search pattern; use *.jsonl for PR8 steps/')
    ap.add_argument('--json', type=Path)
    a = ap.parse_args(argv)
    try:
        measurements = json.loads(a.measurements.read_text(encoding='utf-8')) if a.measurements else []
        if not isinstance(measurements, list) or not all(isinstance(r, dict) for r in measurements):
            raise ValueError('measurements must be a list of verified HT02 records')
        report = analyze(a.inputs, measurements, a.pattern)
    except (ValueError, OSError) as e:
        ap.error(str(e))
    for name, value in [('夹住率（已分类样本）', report['grip']['rate']),
                        ('指间偏移（模型 XY/mm）', report['finger_offset']['model_xy_mm']),
                        ('碰邻块', report['neighbour_contact']['rate']), ('落点偏差/mm', report['landing_error_mm']),
                        ('完整夹取耗时/s', report['pick_seconds'])]:
        print(name, '无数据' if value is None else value)
    print('完整性:', report['grip'], '不完整抓取:', report['incomplete_picks'])
    if a.json:
        write_json(a.json, report)
    return 1 if report['warnings'] else 0


if __name__ == '__main__':
    sys.exit(main())
