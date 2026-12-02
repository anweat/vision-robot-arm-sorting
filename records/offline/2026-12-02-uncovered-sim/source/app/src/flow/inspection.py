"""Simulation-only known-tower inspection through the script runner.

Current images confirm the execution model; no image result overwrites its geometry.
Real consoles fail closed before inspection movement. Hardware support remains pending.
"""
import copy
import json
from pathlib import Path
import shutil
import time

from . import stages as ST


def capture(folder, poses, registration, base_T_map, xy):
    import numpy as np
    import console_grasp as G
    import field_scan as FS
    import stack_scan as S
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for i, row in enumerate(json.loads((registration/'views.json').read_text(encoding='utf-8'))):
        name = f'registration-{i:02d}.jpg'
        shutil.copyfile(registration/row['image'], folder/name)
        rows.append(dict(row, image=name, registration_only=True))
    saved = list(G.OBSTACLES)
    columns = [dict(levels={lv: np.asarray(xy)/100 for lv in S.LEVELS}, ids=set())]
    G.set_obstacles(saved + S.column_obstacles(columns, base_T_map))
    try:
        with G.lease(None) as session:
            for i, item in enumerate(poses):
                G.move_to(session, item['pose'], G.ROLL_ZERO)
                jpeg, status = FS.frame_at_rest(board=False)
                name = f'current-{i:02d}.jpg'
                (folder/name).write_bytes(jpeg)
                rows.append(dict(image=name, readback=status['pose'], command=item['pose']+[G.ROLL_ZERO],
                                 registration_only=False, t=time.time()))
                (folder/'views.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding='utf-8')
    finally:
        G.set_obstacles(saved)


def inspect_tower(ctx, at='tower', registration=None):
    url = ST._use_console(ctx.console)
    if not ctx.really or not ST._is_sim(url):
        raise RuntimeError('look candidate requires an explicit live simulator; hardware is unavailable')
    if at != 'tower':
        raise ValueError('only known tower inspection is implemented')
    import numpy as np
    import stack_scan as S
    import console_step
    ctx.load_latest()
    layers = len(ctx.tower)
    if not 2 <= layers <= 3:
        raise ValueError('known tower must have 2..3 layers')
    top = next(o for o in ctx.scene['objects'] if o['name'] == ctx.tower[-1])
    if registration is None:
        dirs = sorted(ctx.sess.path.glob('scan_*/scan/views.json'))
        if not dirs:
            raise ValueError('no registration scan available')
        registration = dirs[-1].parent
    registration = Path(registration)
    scan, _ = S.load(registration)
    base = np.array([*top['centre_m'][:2], 0, 1.0])
    xy = ((np.linalg.inv(scan.base_T_map) @ base)[:2] * 100).tolist()
    poses = S.plan_known_views(layers, xy, scan.base_T_map, console_step.status()['pose'][:4])
    existing = list(ctx.sess.path.glob('look_*'))
    folder = ctx.sess.path/f'look_{len(existing)+1:03d}'
    folder.mkdir(parents=True)
    (folder/'poses.json').write_text(json.dumps(poses, indent=2), encoding='utf-8')
    if len(poses) < 2:
        result = dict(result='uncertain', reason='no independent safe inspection views')
    else:
        capture(folder, poses, registration, scan.base_T_map, xy)
        result = S.verify_known(folder, layers, xy, top.get('class'))
    now = time.time()
    scene = copy.deepcopy(ctx.scene)
    for obj in scene['objects']:
        if obj['name'] in ctx.tower:
            obj.update(position_source='execution', confirmation=result['result'])
            if result['result'] == 'confirmed':
                obj['last_seen_at'] = now
    ctx.scene = scene
    result.update(layers=layers, target=top['name'], scene_geometry_updated=False)
    (folder/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    (folder/'scene.json').write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding='utf-8')
    ctx.emit('look_result', target=top['name'], result=result['result'], layers=layers, details=result)
    return result
