"""GR6: five simulated two-layer stacks; sample lower-block displacement from release to return.

Requires an explicit simulator URL and verifies mode before any command. No hardware claims.
"""
import argparse
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
from flow import stages as ST
from flow.session import FlowSession


class ObservedConsole(ST.Console):
    def __init__(self, sim, support):
        super().__init__(sim.url)
        self.sim,self.support,self.closed_once,self.before_release=sim,support,False,None

    def gripper(self,action,j6,**kwargs):
        if self.closed_once and action != 'grip':
            self.before_release=self.sim.block_truth(self.support)
        out=super().gripper(action,j6,**kwargs)
        if action=='grip':self.closed_once=True
        return out


def run(console,out,repeat=5):
    sim=H.Sim(console)
    rows=[]
    for seed in range(3,3+repeat):
        sim.map('map_a4_v4');sim.bins(None)
        ids=sim.lay_out([dict(tag='base',category='kitchen',map_cm=[3,18.5]),
                        dict(tag='supply',category='hazardous',map_cm=[-9,18.5])],seed)
        sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
        sess=FlowSession(out/f'seed{seed}')
        before=sim.world()
        sess.save('world.before.json',before)
        sess.save('located.json',sim.located(world=before))
        tuning=H._merge(sim.table_trim(),dict(execute=dict(vertical_retreat=dict(enabled=True)),
                                           search=dict(fine_retry=dict(enabled=True))))
        ST.build_map(sess,tuning=__import__('planning').tuning.load(overrides=tuning))
        p=ST.plan(sess,dict(pick=ids['supply'],to=dict(stack_on=ids['base']),start=sim.pose()[:5],
                            start_j6=sim.pose()[5],tuning=tuning))
        row=dict(seed=seed,planned=p['ok'],executed=False,lower_displacement_mm=None)
        if p['ok']:
            backend=ObservedConsole(sim,ids['base'])
            ex=ST.execute(sess,backend=backend)
            after=sim.world();b=sim.block_truth(ids['base'],after);top=sim.block_truth(ids['supply'],after)
            sess.save('world.after.json',after)
            if backend.before_release is not None:
                sess.save('lower.before-release.json',backend.before_release)
                row['lower_displacement_mm']=round(math.dist(backend.before_release['base_cm'],b['base_cm'])*10,3)
            counts0,counts1=sim.counts(before),sim.counts(after)
            row.update(executed=ex['ok'],stopped=ex['stopped'],landed=top.get('landed'),
                       contacts={k:counts1[k]-counts0[k] for k in counts0})
            row['two_layer_ok']=bool(ex['ok'] and (top.get('landed') or {}).get('on')==ids['base']
                                     and not (top.get('landed') or {}).get('toppled'))
            row['displacement_pass']=bool(row['two_layer_ok'] and row['lower_displacement_mm'] is not None
                                          and row['lower_displacement_mm']<=2)
        rows.append(row);print(json.dumps(row),flush=True)
    report=dict(date='2026-11-30',evidence_type='simulation_only',console=sim.url,sim_speed=sim.speed,
                fault_stop_short_deg=1.5,cases=rows,passed=sum(r.get('displacement_pass',False) for r in rows),
                limits=['Lower-block position is simulator truth, not a camera or caliper measurement.',
                        'Displacement spans just before release through retreat and return.',
                        'No real friction, carried load or mechanical backlash validation.'])
    out.mkdir(parents=True,exist_ok=True)
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--console',required=True);p.add_argument('--out',required=True,type=Path)
    a=p.parse_args();r=run(a.console,a.out)
    sys.exit(0 if r['passed']==5 else 1)
