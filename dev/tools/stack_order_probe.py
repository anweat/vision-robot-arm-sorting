"""ST3 planning-only diagnosis of the preserved PR8 tower; never contacts a controller.

Removal probes are counterfactuals to identify blocking geometry, not executable moves.
Only full-clearance picks are accepted; no tier may ignore neighbours.
"""
import argparse
import copy
import json
from pathlib import Path
import sys
from unittest.mock import patch

from grasp_opening_replay import reconstruct, ROOT
sys.path.insert(0, str(ROOT / 'app/src'))
import planning
from flow import stages as ST, steps as SP
from flow.session import FlowSession
from planning import config as C, planner as PP
from planning.grasp import Target


def run(sources, output):
    scene, settings, provenance = reconstruct(sources)
    settings = copy.deepcopy(settings)
    settings.setdefault('execute', {})['grasp_openings'] = dict(enabled=True, min_extra_gap_m=.008, j6_step_deg=10)
    settings.setdefault('search', {}).update(pitch_step_deg=2, pitch_max_tried=200, grasp_candidate_limit=128)
    rows = []
    floors = [b for b in SP.order_blocks(scene) if b['name'].startswith('floor_')]
    cases = [(b['name'], []) for b in floors]
    cases += [('floor_green', removed) for removed in
              [['tower_yellow'], ['tower_red'], ['tower_red', 'tower_yellow']]]
    for index, (name, removed) in enumerate(cases):
        hypothetical = copy.deepcopy(scene)
        hypothetical['objects'] = [b for b in hypothetical['objects'] if b['name'] not in removed]
        sess = FlowSession(output / f'probe-{index}')
        t = planning.tuning.load(overrides=settings)
        cmap = ST.build_map(sess, hypothetical, tuning=t)
        sess.save('located.json', hypothetical)
        with patch.dict(C.G, {'tiers': ['full']}):
            plan = PP.plan_pick(planning.world(cmap, overrides=settings), [90, 110, 14, 5, 92],
                                Target.from_map(cmap, name, t.table_z))
        sess.save('pick-plan.json', plan.to_dict())
        rows.append(dict(target=name, removed=removed, counterfactual=bool(removed),
                         ok=plan.ok, reasons=plan.reasons, summary=plan.summary))
        print(name, 'removed', removed, 'full pick', plan.ok, flush=True)
    relocations = []
    upper = next(b for b in scene['objects'] if b['name'] == 'tower_yellow')
    for index, spot in enumerate(SP.free_spots(scene, upper)[:SP.SPOT_TRIES]):
        sess = FlowSession(output / f'buffer-{index}')
        t = planning.tuning.load(overrides=settings)
        cmap = ST.build_map(sess, scene, tuning=t)
        task = dict(pick=upper['name'], to=dict(table_m=spot), start=[90, 110, 14, 5, 92], tuning=settings)
        with patch.dict(C.G, {'tiers': ['full']}):
            plan = ST.plan(sess, task, cmap)
        row = dict(spot_m=spot, transfer_plan_ok=plan['ok'], reasons=plan['reasons'], executed=False)
        if plan['ok']:
            after = copy.deepcopy(scene)
            placed = next(b for b in after['objects'] if b['name'] == upper['name'])
            rel = plan['plans'][1]['summary']['release']
            placed.update(centre_m=[v / 100 for v in rel['block_centre_cm'][:2]],
                          yaw_deg=rel['block_yaw_deg'], bottom_m=0.)
            after_sess = FlowSession(sess.path / 'after-model')
            cmap = ST.build_map(after_sess, after, tuning=t)
            after_sess.save('located.json', after)
            with patch.dict(C.G, {'tiers': ['full']}):
                green = PP.plan_pick(planning.world(cmap, overrides=settings), task['start'],
                                     Target.from_map(cmap, 'floor_green', t.table_z))
            after_sess.save('pick-plan.json', green.to_dict())
            row['green_pick_after_transfer_model_ok'] = green.ok
        relocations.append(row)
        print('buffer', spot, row, flush=True)
        if row.get('green_pick_after_transfer_model_ok'):
            break
    return dict(date='2026-11-30', evidence_type='offline_planning_diagnosis', sources=provenance,
                settings=settings, probes=rows, relocation_candidates=relocations,
                feasible_pick_order=[r['target'] for r in rows if not r['removed'] and r['ok']],
                limits=['No controller or execution; no contact or stacking success claim.',
                        'A feasible pick is not a full transfer plan.',
                        'Removed objects are diagnostic only. Buffer plans retain all objects; execution and final stack remain unverified.',
                        'Known tower heights are reconstructed using the block model.'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sources', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    report = run(a.sources, a.out)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')


if __name__ == '__main__':
    main()
