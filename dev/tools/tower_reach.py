"""ST2: model-only layer/reach audit using the release solver and full collision checks.

python dev/tools/tower_reach.py --json records/offline/DATE-tower-reach.json
No controller is imported or contacted. Failed searches are not proofs of physical unreachability.
"""
from __future__ import annotations

import argparse
from datetime import date
import itertools
import json
import math
from pathlib import Path
import platform
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'app/src'))
import numpy as np
import planning
from planning import config as C, gripper as GR, planner as PP, release as RL, scene as S, checks as K, route as RT
from planning.collision_map import CollisionMap
from planning.grasp import Target


def minimum(checks):
    return min(getattr(c, key) for c in checks for key in
               ('platform', 'platform_mesh', 'table', 'obstacles', 'arm_body'))


def fk_grid(held, step=5):
    """Independent forward sampling over J2-J4; all nearest samples get full mesh pose checks later."""
    qs, points = [], []
    axes = [range(math.ceil(C.LIMITS[j][0]), math.floor(C.LIMITS[j][1]) + 1, step) for j in (2, 3, 4)]
    for j2, j3, j4 in itertools.product(*axes):
        q = [90, j2, j3, j4, C.ROLL_ZERO]
        centre, _ = GR.held_base(q, held)
        qs.append(q)
        points.append(centre)
    return np.array(qs), np.array(points)


def checked_releases(w, carry, held, dest, why):
    """Release candidates check hold/open only; add the planner's real lower/back-off sweep checks."""
    out = []
    for rel in RL.candidates(w, carry, held, dest, explain=why, limit=10000):
        wd = RL.world_for(w, dest)
        after = wd.with_extra(rel.placed, w.tuning.target_touch())
        delta = GR.contact(held.side)
        lower = K.move_check(wd, rel.above, rel.pose, delta, held,
                             table_margin=RT.table_allowance(wd, rel.above, rel.pose, delta, held))
        back = K.move_check(after, rel.pose, rel.above, rel.opening.delta, None,
                            table_margin=RT.table_allowance(after, rel.pose, rel.above, rel.opening.delta, None))
        if lower.ok and back.ok:
            rel.checks.update(lower=lower, back_off=back)
            out.append(rel)
        else:
            why.append(f'pitch {rel.pitch} J5 {rel.j5}: lower/back-off refused: '
                       f'{lower.failed() if not lower.ok else back.failed()}')
    return out


def audit(distances=range(20, 28), levels=range(1, 4), grid_step=5):
    started = time.perf_counter()
    m = CollisionMap.empty(table_z_m=C.TABLE_Z)
    ox, oy = C.map_placement('map_a4_v4')
    m.add_box(S.block(ox - .09, oy + .185, 0, 'supply'))
    world = planning.world(m)
    pick = PP.plan_pick(world, [90, 105, 5, 5, C.ROLL_ZERO], Target.from_map(m, 'supply', world.tuning.table_z))
    if not pick.ok:
        raise RuntimeError(f'cannot establish a held-block model at the v4 supply: {pick.reasons}')
    # Preserve the held block from the actual pick solver, not an idealized arbitrary cube pose.
    held, carry = pick.held, pick.end
    sites = [(f'radius-{r}cm', 0., r / 100) for r in distances]
    sites += [('v4-tower', ox + .03, oy + .185), ('v4-supply', ox - .09, oy + .185)]
    rows, grid = [], None
    for name, x, y in sites:
        for level in levels:
            cmap = CollisionMap.empty(table_z_m=world.tuning.table_z)
            for n in range(level - 1):
                box = S.Box('block', f'layer{n + 1}', (x, y, world.tuning.table_z + (n + .5) * C.BLOCK),
                            (C.BLOCK / 2,) * 3, 0)
                cmap.add_box(box)
            w = planning.world(cmap)
            support = cmap.object(f'layer{level - 1}') if level > 1 else None
            dest = RL.Destination(x, y, 0., None, name,
                                  support_z=w.tuning.table_z + (level - 1) * C.BLOCK,
                                  support=cmap.object_box(support['id'], w.tuning.table_z) if support else None,
                                  support_label=support['id'] if support else None)
            why = []
            releases = checked_releases(w, carry, held, dest, why)
            pitches = sorted({r.pitch for r in releases})
            margins = [(minimum(r.checks.values()), r) for r in releases]
            best = max(margins, key=lambda a: a[0]) if margins else None
            row = dict(site=name, base_xy_m=[x, y], radius_cm=round(math.hypot(x, y) * 100, 3), level=level,
                       feasible=bool(releases), sampled_pitch_deg=pitches, release_candidates=len(releases),
                       best_min_margin_mm=round(best[0] * 1000, 4) if best else None,
                       best_release=best[1].to_dict(w.tuning.table_z) if best else None,
                       reasons=why[:12], forward_check=None)
            if not releases:
                if grid is None:
                    grid = fk_grid(held, grid_step)
                qs, centres = grid
                # This audit grid is at J1=90. Rotate it to the site's radial bearing; J5 stays fixed.
                angle = math.atan2(-x, y)
                c, s = math.cos(angle), math.sin(angle)
                rot = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
                pts = centres @ rot.T
                gap = C.R['stack_gap_m'] if level > 1 else C.R['table_gap_m']
                target = np.array([x, y, w.tuning.table_z + (level - .5) * C.BLOCK + gap])
                errors = np.linalg.norm(pts - target, axis=1)
                near = np.argsort(errors)[:8]
                samples = []
                for i in near:
                    q = qs[i].tolist(); q[0] += math.degrees(angle)
                    check = K.pose_check(RL.world_for(w, dest), q, GR.contact(held.side), held, table_margin=-.0005)
                    samples.append(dict(pose=q, position_error_mm=round(float(errors[i]) * 1000, 3),
                                        check=check.to_dict()))
                row['forward_check'] = dict(grid_step_deg=grid_step, samples=len(qs), nearest=samples,
                                             conclusion='Coarse FK/mesh cross-check only; no impossibility claim.')
            rows.append(row)
            print(name, level, 'feasible' if releases else 'no release found', pitches, flush=True)
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    return dict(date=str(date.today()), evidence_type='offline_geometry_only', platform=platform.platform(),
                base_revision=revision, map='map_a4_v4', source_pick=pick.to_dict(), rows=rows,
                recommended_sites=[r['site'] for r in rows if r['site'] == 'v4-tower' and r['level'] == 2 and r['feasible']],
                seconds=round(time.perf_counter() - started, 3),
                limits=['Release/approach/open/back-off geometry only; no transfer-route or vision validation.',
                        'Candidate pitches use configured release search sampling and the source grasp model.',
                        'Full collision margins kept; no touching tier or relaxed tolerances used.',
                        'No hardware tested. No solution found is not proof of unreachability.'])


def clean(value):
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--json', type=Path, required=True)
    ap.add_argument('--grid-step', type=int, choices=(2, 5, 10), default=5)
    a = ap.parse_args(argv)
    report = audit(grid_step=a.grid_step)
    a.json.parent.mkdir(parents=True, exist_ok=True)
    a.json.write_text(json.dumps(clean(report), ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
