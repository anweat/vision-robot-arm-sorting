"""ST3: run the existing stack preset body with opt-in stack_plan ordering on a verified simulator."""
import argparse
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'dev/sim'))
import harness as H
import bench
from flow import orchestrator as O, steps as SP
from flow.session import FlowSession
from planning import tuning as TU


def run(console,out,historical=True,seed=3):
    sim=H.Sim(console);sim.map('map_a4_v4');sim.bins(None)
    if historical:
        sc=bench.load('gr3_tower_20261125')
        ids=sim.lay_out(sc['blocks'],seed)
        tower=[ids['red'],ids['yellow']]
    else:
        ids=sim.lay_out([dict(tag='red',category='hazardous',map_cm=[3,18.5]),
                        dict(tag='green',category='kitchen',map_cm=[-9,18.5])],seed)
        tower=[]
    sim.faults(stop_short_deg=1.5);H.set_speed(sim,20)
    before=sim.world();counts0=sim.counts(before)
    sess=FlowSession(out);sess.save('world.before.json',before)
    source=sess.save('source.json',sim.located(world=before))
    tuned=TU.load(overrides=sim.table_trim())
    tuning_path=sess.save('planning_tuning.json',tuned.raw)
    script=O.load_script(ROOT/'app/config/flows/stack.yaml')
    O._with_source(script['steps'],str(source))
    loop=next(a for a in script['steps'] if 'for_each' in a)
    loop['order']='stack_plan'
    loop['do'][0]['with']['levels']=4 if historical else 2
    O.validate(script)
    sess.save('script.json',script)
    ctx=SP.Context(sess,console=sim.url,really=True,tower=tower,
                   sink=O.make_sink(sess,None,echo=False))
    with patch.dict(os.environ,{'ARM_PLANNING_TUNING':str(tuning_path)}),patch.object(TU,'DEFAULT',tuned):
        result=O.Runner(ctx,script).run()
    after=sim.world();sess.save('world.after.json',after);counts1=sim.counts(after)
    green=sim.block_truth(ids['green'],after)
    stacked=bool((green.get('landed') or {}).get('on')==ids['red'] and not (green.get('landed') or {}).get('toppled'))
    counters={k:counts1[k]-counts0[k] for k in counts0}
    report=dict(date='2026-12-01',evidence_type='simulation_only',historical=historical,seed=seed,
                sim_speed=sim.speed,fault_stop_short_deg=1.5,result=result,tower_model=ctx.tower,
                green_landed=green.get('landed'),two_layer_target_ok=stacked,contacts=counters,
                strict_no_contact_pass=bool(result['state']=='done' and stacked and all(v==0 for v in counters.values())),
                limits=['Truth-based source, no camera/known-height confirmation.',
                        'Historical case supplies the known initial two-layer tower; four layers is an upper bound only.',
                        'Only full collision tiers; at most two tower-top clearings; default preset order unchanged.'])
    sess.save('report.json',report)
    print(json.dumps(report,ensure_ascii=False),flush=True)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--console',required=True);p.add_argument('--out',required=True,type=Path)
    p.add_argument('--two-blocks',action='store_true');p.add_argument('--seed',type=int,default=3)
    a=p.parse_args();r=run(a.console,a.out,not a.two_blocks,a.seed)
    sys.exit(0 if r['strict_no_contact_pass'] else 1)
