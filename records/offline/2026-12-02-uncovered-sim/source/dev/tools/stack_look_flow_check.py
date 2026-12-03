"""Actual placement -> script look -> continue/stop; verified simulator only."""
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


def run(console,out):
    sim=H.Sim(console)
    reports=[]
    for missing in (False,True):
        case='removed' if missing else 'normal'
        sim.map('map_a4_v4');sim.bins(None)
        ids=sim.lay_out([dict(tag='base',category='hazardous',map_cm=[3,18.5]),
                        dict(tag='top',category='kitchen',map_cm=[-9,18.5])],3)
        sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
        sess=FlowSession(out/case);before=sim.world();sess.save('world.before.json',before)
        registration=ST.scan(FlowSession(sess.path/'registration'),console=sim.url,really=True)['scan_dir']
        source=sess.save('source.json',sim.located(world=sim.world()))
        program=dict(name='stack_look_check',steps=[dict(step='scan',with_=dict(source=str(source)))])
        program['steps'][0]['with']=program['steps'][0].pop('with_')
        program['steps'].append(dict(step='home'))
        program['steps'].append(dict(for_each='blocks',order='scene',do=[
            dict(step='plan',**{'with':dict(to='stack',on='top',levels=2)},on_result=dict(base=[dict(next_block=True)])),
            dict(step='grasp',on_result=dict(default=[dict(stop='grasp failed')])),dict(step='check',on_result=dict(default=[dict(stop='not holding')])),dict(step='place',on_result=dict(default=[dict(stop='place failed')])),
            dict(step='look',**{'with':dict(registration=str(registration))}),dict(record='sorted')]))
        program['steps'].append(dict(step='home'))
        sess.save('script.json',program)
        tuned=TU.load(overrides=H._merge(sim.table_trim(),dict(search=dict(fine_retry=dict(enabled=True)))))
        config=sess.save('planning_tuning.json',tuned.raw)
        class FaultRunner(O.Runner):
            def step(self,a,in_block,path=''):
                result=super().step(a,in_block,path)
                if a['step']=='place' and result.result=='done' and missing:
                    sess.save('world.before-injected-removal.json',sim.world())
                    sim.post('/api/sim/remove',dict(id=ids['top']))
                    sess.save('fault-injection.json',dict(kind='simulator_remove_after_real_place',id=ids['top']))
                return result
        ctx=SP.Context(sess,console=sim.url,really=True,sink=O.make_sink(sess,None,echo=False))
        with patch.dict(os.environ,{'ARM_PLANNING_TUNING':str(config)}),patch.object(TU,'DEFAULT',tuned):
            result=FaultRunner(ctx,program).run()
        after=sim.world();sess.save('world.after.json',after)
        inspections=[json.loads(f.read_text(encoding='utf-8')) for f in sess.path.glob('look_*/result.json')]
        counts0,counts1=sim.counts(before),sim.counts(after)
        row=dict(case=case,flow=result,inspections=inspections,contacts={k:counts1[k]-counts0[k] for k in counts0},
                 pass_branch=bool(inspections and (result['state']=='stopped' and inspections[-1]['result']=='missing'
                                  if missing else result['state']=='done' and inspections[-1]['result']=='confirmed')),
                 scene=ctx.scene)
        sess.save('report.json',row);reports.append(row);print(json.dumps({k:v for k,v in row.items() if k!='scene'},ensure_ascii=False),flush=True)
    report=dict(date='2026-12-02',hardware_trials=0,cases=reports,
                pass_both=all(r['pass_branch'] and all(v==0 for v in r['contacts'].values()) for r in reports))
    FlowSession(out).save('report.json',report)
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--console',required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();r=run(a.console,a.out);raise SystemExit(0 if r['pass_both'] else 1)
