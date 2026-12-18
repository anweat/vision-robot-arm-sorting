"""Read-only final-world audit of a four-category/two-bin simulator round.

Capture with --console after bench finishes, or replay the saved --world offline.
The scenario must reset its world/counters before the round. No hardware verdict.
"""
import argparse
import json
from pathlib import Path
import sys

EXPECTED = {'recyclable': 2, 'kitchen': 2, 'hazardous': 3, 'other': 3}


def audit(report, world):
    props = {p['id']: p.get('number') for p in world['props']}
    rows = [dict(id=b['id'], category=b['category'],
                 expected_bin=EXPECTED.get(b['category']), actual_bin=props.get(b.get('inside')),
                 correct=b['category'] in EXPECTED and props.get(b.get('inside')) == EXPECTED[b['category']])
            for b in world['blocks']]
    categories = [r['category'] for r in rows]
    four_classes = len(rows) == 4 and sorted(categories) == sorted(EXPECTED)
    cases = report.get('cases', [])
    executed = len(cases) == 4 and all(c.get('executed') is True and c.get('ok') is True for c in cases)
    # Counters are read from the entire reset world, including scanning motions.
    contacts = {k: (world.get(k) or {}).get('count')
                for k in ('contacts', 'block_contacts', 'platform_contacts')}
    final_correct = four_classes and executed and all(r['correct'] for r in rows)
    return dict(evidence_type='simulation_final_world_only', hardware_trials=0,
                scenario=report.get('scenario'), seed=report.get('seed'), placements=rows,
                all_four_executed=executed, all_four_final_correct=final_correct, contacts=contacts,
                strict_no_contact_pass=final_correct and all(type(v) is int and v == 0 for v in contacts.values()),
                limits=['Per-case scans are used; this does not validate a no-rescan application flow or SP4.',
                        'Final membership uses simulator geometry, not hardware evidence.'])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--report', type=Path, required=True)
    ap.add_argument('--world', type=Path, required=True)
    ap.add_argument('--console', help='Verified simulator URL; capture current world after the round.')
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    if a.console:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))
        import harness as H
        sim = H.Sim(a.console)
        world = sim.world()
        # Match harness counters, whose source is the world's contacts dictionary.
        a.world.write_text(json.dumps(world, ensure_ascii=False, indent=2), encoding='utf-8')
    else:
        world = json.loads(a.world.read_text(encoding='utf-8'))
    result = audit(json.loads(a.report.read_text(encoding='utf-8')), world)
    a.out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['strict_no_contact_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
