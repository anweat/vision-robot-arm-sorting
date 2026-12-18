"""Offline audit of bench report.json: completion and zero-contact acceptance are separate.

python archive/tools/convergence_audit.py <bench output directories> ... --json report.json
Unknown/unexecuted contact samples never become zero. Does not contact a console.
"""
import argparse
import hashlib
import json
from pathlib import Path


def audit(inputs):
    runs=[]
    for path in inputs:
        root=Path(path)
        candidates=sorted(root.rglob('report.json')) if root.is_dir() else [root]
        for p in candidates:
            d=json.loads(p.read_text(encoding='utf-8'))
            rows=[]
            for c in d['cases']:
                truth=c.get('truth') or {}
                contacts={key:truth.get(key) for key in ('contacts','block_contacts','platform_contacts')}
                zero=all(type(v) is int and v==0 for v in contacts.values())
                rows.append(dict(case=c['case'],planned=c.get('planned') is True,
                                 executed=c.get('executed') is True,scenario_ok=c.get('ok') is True,
                                 contacts=contacts,strict_no_contact_pass=bool(c.get('executed') and c.get('ok') and zero),
                                 reasons=c.get('reasons',[]),stopped=c.get('stopped'),
                                 execute_s=c.get('execute_s'),off_target_mm=truth.get('off_target_mm')))
            runs.append(dict(file=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),scenario=d['scenario'],
                             overrides=d.get('overrides'),seed=d.get('seed'),sim_speed=d.get('sim_speed'),cases=rows,
                             strict_no_contact_pass=bool(rows) and all(c['strict_no_contact_pass'] for c in rows)))
    if not runs:raise ValueError('no bench report.json files found')
    return dict(evidence_type='simulation_audit_only',runs=runs,
                note='scenario_ok is the original bench verdict; strict acceptance additionally requires execution and all three contact counters equal to zero.')


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('inputs',nargs='+');ap.add_argument('--json',type=Path,required=True)
    a=ap.parse_args(argv);r=audit(a.inputs)
    a.json.parent.mkdir(parents=True,exist_ok=True)
    a.json.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    for run in r['runs']:
        print(run['file'],'complete',sum(c['scenario_ok'] for c in run['cases']),'/',len(run['cases']),
              'strict zero-contact',sum(c['strict_no_contact_pass'] for c in run['cases']),'/',len(run['cases']))
    return 0


if __name__=='__main__':raise SystemExit(main())
