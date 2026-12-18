"""GR3: compare legacy/dense openings on a tower reconstructed from preserved PR8 evidence.

python archive/tools/grasp_opening_replay.py --sources <PR8 stacking-logs/sources> --json report.json
Read-only geometry replay. The known two-layer state replaces the flattened yellow detection;
layer heights are the 3 cm block model, not measured heights. No controller is contacted.
"""
import argparse
import copy
import hashlib
import json
from datetime import date
from pathlib import Path
import sys
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'app/src'))
from flow import stages as ST
from flow.session import FlowSession
import planning
from planning import config as C, planner as PP
from planning.grasp import Target


def reconstruct(sources):
    a=Path(sources)/'first-two-layer-stack.json';b=Path(sources)/'third-layer-progress.json'
    first=json.loads(a.read_text(encoding='utf-8'));third=json.loads(b.read_text(encoding='utf-8'))
    base=next(o for o in first['evidence']['located']['objects'] if o.get('colour')=='red')
    green=next(o for o in third['first_scan']['objects'] if o.get('colour')=='green')
    blue=next(o for o in third['first_scan']['objects'] if o.get('colour')=='blue')
    lower=copy.deepcopy(base);lower.update(id=1,name='tower_red',bottom_m=0.)
    upper=copy.deepcopy(lower);upper.update(id=2,name='tower_yellow',colour='yellow',bottom_m=.03)
    target=copy.deepcopy(green);target.update(id=4,name='floor_green',bottom_m=0.)
    blue=copy.deepcopy(blue);blue.update(id=3,name='floor_blue',bottom_m=0.)
    located=dict(objects=[lower,upper,blue,target],table_z_m=third['first_scan']['table_z_m'],
                 placed_by='PR8 replay: confirmed tower model + remaining-scan floor objects')
    tuning=copy.deepcopy(first['evidence']['plan']['tuning']['values'])
    return located,tuning,[dict(file=p.name,sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in (a,b)]


def run(sources,out):
    located,tuning,provenance=reconstruct(sources)
    report=dict(date=str(date.today()),evidence_type='offline_reconstruction',sources=provenance,located=located,
                source_commit='6d86de7dcc89c6b0c15ec8f895f42e1008e32219',results=[],
                limits=['Known tower levels are a block-size model; no fresh height or position measurement.',
                        'Only full-clearance picks; no touching/pipeline tiers and no controller contact.',
                        'Unverified/noisy detections are excluded, as in the original four-object reconstruction.'])
    for enabled in (False,True):
        settings=copy.deepcopy(tuning)
        settings.setdefault('execute',{})['grasp_openings']={'enabled':enabled,'min_extra_gap_m':.008,'j6_step_deg':10}
        tu=planning.tuning.load(overrides=settings)
        sess=FlowSession(out/('dense' if enabled else 'legacy'))
        cmap=ST.build_map(sess,located,tuning=tu);sess.save('located.json',located)
        w=planning.world(cmap,overrides=settings)
        with patch.dict(C.G,{'tiers':['full']}):
            plan=PP.plan_pick(w,[90,110,14,5,92],Target.from_map(cmap,'floor_green',tu.table_z))
        sess.save('pick-plan.json',plan.to_dict())
        row=dict(dense_openings=enabled,ok=plan.ok,summary=plan.summary,reasons=plan.reasons)
        report['results'].append(row)
        print('dense' if enabled else 'legacy','pick',plan.ok,plan.summary.get('open_j6'),plan.reasons[:2])
    return report


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--sources',type=Path,required=True)
    ap.add_argument('--json',type=Path,required=True);a=ap.parse_args(argv)
    r=run(a.sources,a.json.parent/(a.json.stem+'-details'))
    a.json.parent.mkdir(parents=True,exist_ok=True)
    a.json.write_text(json.dumps(r,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    return 0


if __name__=='__main__':sys.exit(main())
