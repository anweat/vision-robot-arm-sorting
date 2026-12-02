"""SP4 experimental lookahead using existing return_to and full revalidation.

No application defaults change. One initial truth scene; later geometry comes from releases.
Rejecting lookahead/return planning retains the original observe return. No inter-block scans.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import sys
os.environ['ARM_MAP']='map_a4_v4'
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import stages as ST
from flow.session import FlowSession
from pipeline.bin_routing import scene_bin
from planning import tuning as TU
EXPECTED={'recyclable':2,'kitchen':2,'hazardous':3,'other':3}


def after_release(scene,p):
    result=copy.deepcopy(scene);rel=p['plans'][1]['summary']['release']
    obj=next(o for o in result['objects'] if o['name']==p['task']['pick'])
    obj.update(centre_m=[v/100 for v in rel['block_centre_cm'][:2]],
               bottom_m=rel['block_bottom_above_table_cm']/100,yaw_deg=rel['block_yaw_deg'],placed_by_flow=True)
    obj.pop('map_cm',None)
    return result


def plan(sess,scene,bid,start,tuning,return_to):
    sess.save('located.json',scene);ST.build_map(sess,tuning=TU.load(overrides=tuning))
    obj=next(o for o in scene['objects'] if o['name']==bid)
    to=scene_bin(scene['objects'],obj['class'])
    return ST.plan(sess,dict(pick=bid,to=dict(bin=to['name']),start=start[:5],start_j6=start[5],
                             return_to=return_to,tuning=tuning))


def run(console,out):
    sim=H.Sim(console);runs=[]
    for chain in (False,True):
        name='chained' if chain else 'baseline';sess=FlowSession(out/name)
        sim.map('map_a4_v4');sim.bins(None)
        ids=sim.lay_out([dict(tag=c,category=c,map_cm=[x,18.5],yaw=y) for c,x,y in
                        [('recyclable',-9,5),('kitchen',-3,0),('hazardous',3,-5),('other',9,10)]],7)
        sim.bins('bins_acrylic_v2_pair');sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
        backend=ST.Console(sim.url)
        try:backend.move(ST.OBSERVE);backend.gripper('open',30)
        finally:backend.close()
        before=sim.world();sess.save('world.before.json',before)
        scene=sim.located('bins_acrylic_v2_pair',before);sess.save('source.json',scene)
        tuning=H._merge(sim.table_trim(),dict(search=dict(fine_retry=dict(enabled=True)),execute=dict(grasp_openings=dict(enabled=True))))
        if TU.load(overrides=tuning).trims.get('j5_trim_deg',0):raise ValueError('experiment currently requires zero J5 trim')
        tasks=list(ids.values());rows=[]
        for index,bid in enumerate(tasks):
            step=FlowSession(sess.path/f'block-{index+1}');p=plan(step,scene,bid,sim.pose(),tuning,ST.OBSERVE)
            row=dict(id=bid,planned=p['ok'],executed=False,chain=False,fallback=None)
            if not p['ok']:
                row['reasons']=p['reasons'];rows.append(row);break
            predicted=after_release(scene,p)
            if chain and index+1<len(tasks):
                end=p['plans'][1]['steps'][-1]
                future=FlowSession(step.path/'lookahead')
                q=plan(future,predicted,tasks[index+1],end['joints']+[end['j6']],tuning,ST.OBSERVE)
                if q['ok']:
                    hover=[s for s in q['plans'][0]['steps'] if s['kind']=='move' and s['name'].startswith('to hover')][-1]['joints']
                    candidate=FlowSession(step.path/'candidate-return')
                    task=dict(p['task'],return_to=hover)
                    candidate.save('located.json',scene);ST.build_map(candidate,tuning=TU.load(overrides=tuning))
                    alternate=ST.plan(candidate,task)
                    if alternate['ok']:
                        p=alternate;step=candidate;predicted=after_release(scene,p);row['chain']=True
                    else:row['fallback']='return path rejected; original observe return retained'
                else:row['fallback']='next full plan rejected; original observe return retained'
            row['transition_moves']=sum(s['kind']=='move' and (s['plan']=='transit' or s['name'].startswith('to hover')) for s in p['steps'])
            ex=ST.execute(step,really=True,console=sim.url)
            row.update(executed=ex['ok'],stopped=ex['stopped']);rows.append(row)
            if not ex['ok']:break
            scene=predicted
        after=sim.world();sess.save('world.after.json',after);sess.save('predicted.scene.json',scene)
        placement=[]
        for cat,bid in ids.items():
            b=sim.block_truth(bid,after);number=next((o.get('number') for o in after['props'] if o['id']==b.get('inside')),None)
            placement.append(dict(id=bid,category=cat,actual_bin=number,correct=number==EXPECTED[cat]))
        c0,c1=sim.counts(before),sim.counts(after)
        row=dict(mode=name,cases=rows,placements=placement,transition_moves=sum(r.get('transition_moves',0) for r in rows),
                 completed=sum(r['executed'] for r in rows),contacts={k:c1[k]-c0[k] for k in c0})
        row['strict_pass']=row['completed']==4 and all(p['correct'] for p in placement) and all(v==0 for v in row['contacts'].values())
        runs.append(row);sess.save('report.json',row);print(json.dumps(row,ensure_ascii=False),flush=True)
    result=dict(date='2026-12-02',hardware_trials=0,runs=runs,
                accepted=all(r['strict_pass'] for r in runs) and runs[1]['transition_moves']<runs[0]['transition_moves'],
                limits=['Experimental driver only; no default flow or production chain switch.',
                        'No rescan or truth refresh after initial scene; later scenes use planned releases.',
                        'First test requires zero J5 trim; hardware support is not asserted.'])
    FlowSession(out).save('report.json',result);return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=run(a.console,a.out);raise SystemExit(0 if r['accepted'] else 1)
