"""ST4 camera simulation: known two-layer top present/removed, using shared independent inspection poses.

Earlier field frames are reused only for fixed-map registration, never current object evidence.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import time
import math

import numpy as np

os.environ['ARM_MAP']='map_a4_v4'
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import stages as ST
from flow.session import FlowSession
import stack_scan as S
import console_grasp as G
import field_scan as FS


def take(run,poses,registration,base_T_map):
    run.mkdir(parents=True,exist_ok=True)
    rows=[]
    for index,row in enumerate(json.loads((registration/'views.json').read_text(encoding='utf-8'))):
        name=f'calibration-{index:02d}.jpg'
        shutil.copyfile(registration/row['image'],run/name)
        rows.append(dict(row,image=name,registration_only=True))
    columns=[dict(levels={lv:np.array([.03,.185]) for lv in S.LEVELS},ids=set())]
    saved=list(G.OBSTACLES)
    G.set_obstacles(saved+S.column_obstacles(columns,base_T_map))
    try:
        with G.lease(None) as session:
            for index,item in enumerate(poses):
                G.move_to(session,item['pose'],G.ROLL_ZERO)
                jpeg,status=FS.frame_at_rest(board=False)
                name=f'inspection-{index:02d}.jpg';(run/name).write_bytes(jpeg)
                rows.append(dict(image=name,readback=status['pose'],command=item['pose']+[G.ROLL_ZERO],
                                 purpose='verify_known',registration_only=False,t=time.time()))
                (run/'views.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf-8')
    finally:G.set_obstacles(saved)
    return rows


def run(console,out):
    sim=H.Sim(console);sim.map('map_a4_v4');sim.bins(None);sim.reset(3)
    backend=ST.Console(sim.url)
    try:backend.gripper('open',30)
    finally:backend.close()
    layout=[dict(tag='base',category='hazardous',map_cm=[3,18.5],yaw=0),
            dict(tag='top',category='kitchen',map_cm=[3,18.5],yaw=0)]
    ids=sim.lay_out(layout,3);sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
    sess=FlowSession(out);before=sim.world();sess.save('world.before.json',before)
    scanned=ST.scan(FlowSession(sess.path/'registration'),console=sim.url,really=True)
    registration=Path(scanned['scan_dir'])
    after_registration=sim.world();sess.save('world.after-registration.json',after_registration)
    cr0,cr1=sim.counts(before),sim.counts(after_registration)
    registration_contacts={k:cr1[k]-cr0[k] for k in cr0}
    scan,_=S.load(registration)
    poses=S.plan_known_views(2,[3,18.5],scan.base_T_map,sim.pose()[:4])
    sess.save('inspection-plan.json',poses)
    results=[]
    for present,name in [(True,'present'),(False,'removed')]:
        if not present:
            sim.lay_out(layout[:1],3);sim.faults(stop_short_deg=1.5)
        initial=sim.world();folder=sess.path/name
        take(folder,poses,registration,scan.base_T_map)
        result=S.verify_known(folder,2,[3,18.5],'kitchen') if poses else dict(result='uncertain',reason='no independent safe views')
        after=sim.world();FlowSession(folder).save('world.before.json',initial);FlowSession(folder).save('world.after.json',after)
        c0,c1=sim.counts(initial),sim.counts(after)
        counters={k:c1[k]-c0[k] for k in c0}
        shifts={b['id']:round(math.dist(b['base_cm'],sim.block_truth(b['id'],after)['base_cm'])*10,3)
                for b in initial['blocks']}
        row=dict(name=name,top_present=present,result=result,inspection_views=len(poses),contacts=counters,
                 block_shift_mm=shifts,expected_result='confirmed' if present else 'missing',
                 correct=(result['result']=='confirmed') if present else (result['result']=='missing'),
                 safely_not_confirmed=not present and result['result']!='confirmed')
        results.append(row);print(json.dumps(row,ensure_ascii=False),flush=True)
    # Resetting the scene resets counters; per-case counters above are authoritative.
    report=dict(date='2026-12-01',evidence_type='simulation_camera_only',console=sim.url,sim_speed=sim.speed,
                fault_stop_short_deg=1.5,results=results,registration_contacts=registration_contacts,
                pass_both=bool(all(r['correct'] and all(c==0 for c in r['contacts'].values())
                                  and all(v<=2 for v in r['block_shift_mm'].values()) for r in results)
                               and all(c==0 for c in registration_contacts.values())),
                limits=['Reused field images establish fixed-map registration only and are excluded from object confirmation.',
                        'No flow look step, state correction, hardware or physical height measurement.',
                        'Same camera/render model makes simulation optimistic. Thresholds need physical validation.'])
    sess.save('report.json',report)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=run(a.console,a.out);sys.exit(0 if r['pass_both'] else 1)
