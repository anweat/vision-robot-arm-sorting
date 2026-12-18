"""Four-category, two-bin flow with a single truth-based initial scene; no inter-block rescans.

Used to check the application baseline before SP4. Chaining is not implemented here.
Requires a verified simulator.
"""
import argparse
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

os.environ['ARM_MAP']='map_a4_v4'
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import orchestrator as O, steps as SP, stages as ST
from flow.session import FlowSession
from planning import tuning as TU
from map_registration import TableMap


def script(source):
    params=dict(to='by_class')
    return dict(name='four_block_check',speed=20,steps=[
        dict(step='scan',**{'with':dict(source=str(source))}),
        dict(for_each='blocks',order='reach',do=[
            dict(step='plan',**{'with':params},on_result=dict(rejected=[dict(stop='plan rejected')],
                                                          no_destination=[dict(stop='destination unavailable')])),
            dict(step='grasp',on_result=dict(failed=[dict(stop='grasp failed')])),
            dict(step='check',on_result=dict(holding=[],default=[dict(step='back_off'),dict(stop='not holding')])),
            dict(step='place',on_result=dict(failed=[dict(stop='place failed')])),
            dict(record='sorted')]),
        dict(step='home')])


def run(console,out,seed=3,layout='spread',strict_full=False):
    sim=H.Sim(console);sim.map('map_a4_v4');sim.bins(None);sim.reset(seed);sim.faults()
    backend=ST.Console(sim.url)
    try:backend.move(ST.OBSERVE);backend.gripper('open',30)
    finally:backend.close()
    if layout=='spread':
        table=TableMap();points=[(-.105,.22),(.105,.22),(-.04,.265),(.04,.265)]
        positions=[[float(v)*100 for v in table.base_to_map([x,y,0])[:2]] for x,y in points]
    else:positions=[[-9,18.5],[-3,18.5],[3,18.5],[9,18.5]]
    cats=['hazardous','kitchen','other','recyclable']
    blocks=[dict(tag=cat,category=cat,map_cm=xy,yaw=0) for cat,xy in zip(cats,positions)]
    ids=sim.lay_out(blocks,seed);sim.bins('bins_acrylic_v2_pair');sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
    before=sim.world();sess=FlowSession(out);sess.save('world.before.json',before);sess.save('layout.json',blocks)
    source=sess.save('source.json',sim.located('bins_acrylic_v2_pair',before))
    search=dict(fine_retry=dict(enabled=True))
    if strict_full:search['grasp_tiers']=['full']
    tuned=TU.load(overrides=H._merge(sim.table_trim(),dict(search=search,execute=dict(grasp_openings=dict(enabled=True)))))
    tuning_path=sess.save('planning_tuning.json',tuned.raw)
    program=script(source);O.validate(program);sess.save('script.json',program)
    ctx=SP.Context(sess,console=sim.url,really=True,sink=O.make_sink(sess,None,echo=False))
    with patch.dict(os.environ,{'ARM_PLANNING_TUNING':str(tuning_path)}),patch.object(TU,'DEFAULT',tuned):
        result=O.Runner(ctx,program).run()
    after=sim.world();sess.save('world.after.json',after)
    c0,c1=sim.counts(before),sim.counts(after)
    rows=[]
    expected={'recyclable':2,'kitchen':2,'hazardous':3,'other':3}
    for cat,bid in ids.items():
        b=sim.block_truth(bid,after)
        actual=next((p.get('number') for p in after['props'] if p['id']==b.get('inside')),None)
        rows.append(dict(category=cat,id=bid,expected_bin=expected[cat],actual_bin=actual,correct=actual==expected[cat]))
    plans=[]
    for file in sorted((sess.path/'blocks').glob('*/plan.json')):
        p=json.loads(file.read_text(encoding='utf-8'))
        place=next((m for m in p['plans'] if m['kind']=='place'),{})
        plans.append(dict(block=file.parent.name,ok=p['ok'],destination=place.get('summary',{}).get('destination'),
                          return_to=p['task'].get('return_to',p['task'].get('start',ST.OBSERVE)),
                          transition_move_steps=sum(s['kind']=='move' and (s['plan']=='transit' or s['name'].startswith('to hover')) for s in p['steps'])))
    report=dict(date='2026-12-01',evidence_type='simulation_flow_only',seed=seed,layout=layout,chain=False,strict_full=strict_full,
                sim_speed=sim.speed,fault_stop_short_deg=1.5,result=result,placements=rows,plans=plans,
                contacts={k:c1[k]-c0[k] for k in c0},
                all_four_correct=result['state']=='done' and all(r['correct'] for r in rows),
                limits=['One initial truth-based scene; no image recognition or inter-block rescan.',
                        'Baseline diagnosis only; no chained-return implementation or SP4 acceptance.',
                        'Dense openings and fine search explicitly enabled; strict_full optionally restricts existing tiers.'])
    report['strict_no_contact_pass']=report['all_four_correct'] and all(v==0 for v in report['contacts'].values())
    sess.save('report.json',report);print(json.dumps(report,ensure_ascii=False),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--strict-full',action='store_true');p.add_argument('--seed',type=int,default=3);p.add_argument('--layout',choices=['spread','row'],default='spread')
    a=p.parse_args();r=run(a.console,a.out,a.seed,a.layout,a.strict_full);sys.exit(0 if r['strict_no_contact_pass'] else 1)
