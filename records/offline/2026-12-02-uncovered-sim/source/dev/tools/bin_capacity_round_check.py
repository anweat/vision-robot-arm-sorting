"""Two actual simulated four-category rounds, plus separate full/empty admission fixtures."""
import argparse
import json
import os
from pathlib import Path
import sys
os.environ['ARM_MAP']='map_a4_v4'
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import steps as SP, stages as ST
from flow.session import FlowSession
from pipeline.bin_routing import scene_bin
from planning import tuning as TU
EXPECTED={'recyclable':2,'kitchen':2,'hazardous':3,'other':3}


def snapshot(sim,sess):
    w=sim.world();sess.save('located.json',sim.located('bins_acrylic_v2_pair',w))
    sess.save('world.json',w);return w


def run(console,out):
    sim=H.Sim(console);sim.map('map_a4_v4');sim.bins(None);sim.reset(7);sim.bins('bins_acrylic_v2_pair')
    sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
    before=sim.world();rows=[];ids=[]
    tuning=H._merge(sim.table_trim(),dict(search=dict(fine_retry=dict(enabled=True))))
    for round_no in (1,2):
        spawned=[(cat,sim.block(cat,[x,18.5],yaw)) for cat,x,yaw in
                 [('recyclable',-9,5),('kitchen',-3,0),('hazardous',3,-5),('other',9,10)]]
        ids.extend(bid for _,bid in spawned)
        for cat,bid in spawned:
            sess=FlowSession(out/f'round{round_no}'/cat);w=snapshot(sim,sess)
            located=sess.load('located.json');obj=next(o for o in located['objects'] if o['name']==bid)
            target=scene_bin(located['objects'],cat)
            count=sum(SP.in_bin(o,located)==target['name'] for o in located['objects'] if o.get('kind')=='block')
            row=dict(round=round_no,category=cat,id=bid,count_before=count,planned=False,executed=False,correct=False)
            if count>=4:row['reason']='bin full before planning'
            else:
                ST.build_map(sess,tuning=TU.load(overrides=tuning))
                pose=sim.pose()
                p=ST.plan(sess,dict(pick=bid,to=dict(bin=target['name']),start=pose[:5],start_j6=pose[5],tuning=tuning))
                row.update(planned=p['ok'],reasons=p['reasons'])
                if p['ok']:
                    ex=ST.execute(sess,really=True,console=sim.url)
                    row.update(executed=ex['ok'],stopped=ex['stopped'])
            w2=sim.world();sess.save('world.after.json',w2)
            actual=next((p.get('number') for p in w2['props'] if p['id']==sim.block_truth(bid,w2).get('inside')),None)
            row.update(actual_bin=actual,correct=row['executed'] and actual==EXPECTED[cat])
            rows.append(row);sess.save('result.json',row);print(json.dumps(row,ensure_ascii=False),flush=True)
    final=sim.world();FlowSession(out).save('world.final-two-rounds.json',final)
    placements=[dict(id=bid,category=sim.block_truth(bid,final)['category'],inside=sim.block_truth(bid,final).get('inside')) for bid in ids]
    # A separate, labelled setup tests admission with four visible occupants; no successful-placement claim.
    sim.reset(19)
    fixture=FlowSession(out/'admission-fixture');full_ids=[]
    for cat,number in [('kitchen',2),('hazardous',3)]:
        target=next(o for o in sim.located('bins_acrylic_v2_pair')['objects'] if o.get('name')==f'bin{number}')
        from map_registration import TableMap
        xy=TableMap().base_to_map([*target['centre_m'],0])[:2]*100
        for _ in range(4):full_ids.append(sim.block(cat,list(xy)))
    probes=[]
    for cat in EXPECTED:
        bid=sim.block(cat,[-9,18.5]);sess=FlowSession(fixture.path/cat);snapshot(sim,sess);ST.build_map(sess)
        scene=sess.load('located.json');ctx=SP.Context(sess,console=sim.url,scene=scene,first_scene=scene,
                            map_path=sess.file('collision_map.json'),block=next(o for o in scene['objects'] if o['name']==bid))
        result=SP.plan(ctx);probes.append(dict(category=cat,result=result.result,summary=result.summary))
        sim.post('/api/sim/remove',dict(id=bid))
    fixture.save('full-probes.json',probes);fixture.save('world.full.json',sim.world())
    for bid in full_ids:sim.post('/api/sim/remove',dict(id=bid))
    bid=sim.block('kitchen',[-9,18.5]);empty=FlowSession(out/'after-empty');snapshot(sim,empty)
    ST.build_map(empty,tuning=TU.load(overrides=tuning));scene=empty.load('located.json')
    ctx=SP.Context(empty,console=sim.url,scene=scene,first_scene=scene,map_path=empty.file('collision_map.json'),
                   block=next(o for o in scene['objects'] if o['name']==bid))
    resumed=SP.plan(ctx,tuning=tuning)
    counts0,counts1=sim.counts(before),sim.counts(final)
    result=dict(date='2026-12-02',hardware_trials=0,cases=rows,final_placements=placements,
                completed=sum(r['correct'] for r in rows),total=8,full_fixture=probes,after_empty_result=resumed.result,
                contacts={k:counts1[k]-counts0[k] for k in counts0},
                limits=['Initial location and per-case refresh use simulator truth, not camera scans.',
                        'Full-bin admission is a separately injected fixture, not eight accepted physical placements.'])
    result['strict_pass']=result['completed']==8 and all(v==0 for v in result['contacts'].values())
    FlowSession(out).save('report.json',result);return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=run(a.console,a.out);raise SystemExit(0 if r['strict_pass'] else 1)
