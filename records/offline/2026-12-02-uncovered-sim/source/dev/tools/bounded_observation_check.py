"""Clutter + known two-layer tower: baseline versus bounded near views, simulation only."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time
import numpy as np
os.environ['ARM_MAP']='map_a4_v4'
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import stages as ST, steps as SP
from flow.session import FlowSession
from pipeline.observation import reconcile_towers
import stack_scan as S
import console_grasp as G


def metrics(located,scene,world,tower,known):
    targets=[b for b in world['blocks'] if b['id']!=tower[0]] # hidden base not required to be detected
    detected=[o for o in located['objects'] if o.get('kind')=='block']
    pairs=sorted((math.dist(o['centre_m'],[v/100 for v in b['base_cm'][:2]]),i,j)
                 for i,o in enumerate(detected) for j,b in enumerate(targets) if o.get('class')==b['category'])
    used_o=set();used_b=set();errors=[]
    for d,i,j in pairs:
        if d<=.02 and i not in used_o and j not in used_b:
            used_o.add(i);used_b.add(j);errors.append(d*1000)
    fixed=reconcile_towers(located,known,tower)
    return dict(detected=len(detected),matched=len(used_b),visible_targets=len(targets),
                unmatched_detections=len(detected)-len(used_o),missed_targets=len(targets)-len(used_b),
                centre_error_p90_mm=round(float(np.percentile(errors,90)),2) if errors else None,
                no_roi=sum((c.get('checks') or {}).get('result')=='no roi' for c in scene['cubes']),
                known_tower_preserved=all(any(o['name']==bid and o.get('bottom_m')==k.get('bottom_m')
                     for o in fixed['objects']) for bid in tower for k in known['objects'] if k['name']==bid),
                uncertain=sum(o.get('confirmation')=='uncertain' for o in detected),reconciled=fixed)


def run(console,out):
    sim=H.Sim(console);sim.map('map_a4_v4');sim.bins(None)
    original_call=sim.cs.call
    def checked_call(path,*args,**kwargs):
        if sim.cs.BASE.rstrip('/') != sim.url.rstrip('/'):
            raise RuntimeError(f'console unexpectedly changed: {sim.cs.BASE}')
        try:return original_call(path,*args,**kwargs)
        except Exception as exc:
            FlowSession(out).append('request-failures.jsonl',dict(console=sim.cs.BASE,path=path,error=repr(exc)))
            raise
    sim.cs.call=checked_call
    ids=sim.lay_out([dict(tag='base',category='hazardous',map_cm=[3,18.5]),
                    dict(tag='top',category='kitchen',on='base'),
                    dict(tag='near',category='recyclable',map_cm=[-3,18.5],yaw=35),
                    dict(tag='other',category='other',map_cm=[-7,17],yaw=-30)],23)
    sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
    tower=[ids['base'],ids['top']];before=sim.world();known=sim.located(world=before)
    FlowSession(out).save('world.before.json',before)
    reports=[]
    saved=list(G.OBSTACLES)
    try:
        for bounded in (False,True):
            name='bounded' if bounded else 'baseline';sess=FlowSession(out/name);began=time.monotonic()
            w0=sim.world()
            if bounded:
                ctx=SP.Context(sess,console=sim.url,really=True,scene=known,first_scene=known,tower=tower)
                outcome=SP.scan(ctx,refine=dict(mode='weak',rounds=2,max_views=8))
                sub=FlowSession(sess.path/'scan_01');folder=sub.path/'scan'
                views=json.loads((folder/'views.json').read_text(encoding='utf-8'))
                scan=dict(scan_dir=str(folder),views=len(views),refine_views=len(views)-8,result=outcome.result)
                located=sub.load('located.before-tower-reconciliation.json')
                sess.save('flow.scene.json',ctx.scene)
                assert len({o['id'] for o in ctx.scene['objects']})==len(ctx.scene['objects'])
                assert len({o['name'] for o in ctx.scene['objects']})==len(ctx.scene['objects'])
            else:
                scan=ST.scan(sess,console=sim.url,really=True,refine=False)
                ST.locate(sess);located=sess.load('located.json')
            scene=json.loads((Path(scan['scan_dir'])/'scene.json').read_text(encoding='utf-8'))
            m=metrics(located,scene,before,tower,known)
            if bounded:
                actual={o['name']:o for o in ctx.scene['objects']}
                m['known_tower_preserved']=all(bid in actual and actual[bid].get('bottom_m')==k.get('bottom_m')
                     and actual[bid]['centre_m']==k['centre_m'] for bid in tower for k in known['objects'] if k['name']==bid)
            w1=sim.world();sess.save('world.after.json',w1)
            c0,c1=sim.counts(w0),sim.counts(w1)
            report=dict(mode=name,seconds=round(time.monotonic()-began,2),scan=scan,metrics=m,
                        contacts={k:c1[k]-c0[k] for k in c0})
            reports.append(report);sess.save('report.json',report);print(json.dumps(report,ensure_ascii=False),flush=True)
            if not bounded:
                reg,_=S.load(Path(scan['scan_dir']))
                columns=[dict(levels={lv:np.array([.03,.185]) for lv in S.LEVELS},ids=set())]
                G.set_obstacles(saved+S.column_obstacles(columns,reg.base_T_map))
        after=sim.world()
    finally:G.set_obstacles(saved)
    bounds=json.loads((Path(reports[-1]['scan']['scan_dir'])/'bounded_observation.json').read_text(encoding='utf-8'))
    result=dict(date='2026-12-02',hardware_trials=0,cases=reports,
                bounds_respected=bounds['added_views']<=8 and len(bounds['rounds'])<=2,
                used_added_views=bounds['added_views'],rounds=bounds['rounds'],
                known_tower_preserved=reports[-1]['metrics']['known_tower_preserved'],
                shifts_mm={b['id']:round(math.dist(b['base_cm'],sim.block_truth(b['id'],after)['base_cm'])*10,3) for b in before['blocks']},
                limits=['Known tower identity/geometry supplied from execution-model fixture.',
                        'No deletion of unconfirmed detections; visibility-backed deletion not implemented.',
                        'No alternate-azimuth search, four-layer inference, hardware or recognition accuracy claim.'])
    result['safe_bounded_pass']=result['bounds_respected'] and result['known_tower_preserved'] and all(
        all(v==0 for v in r['contacts'].values()) for r in reports) and all(v<=2 for v in result['shifts_mm'].values())
    FlowSession(out).save('report.json',result);return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=run(a.console,a.out);raise SystemExit(0 if r['safe_bounded_pass'] else 1)
