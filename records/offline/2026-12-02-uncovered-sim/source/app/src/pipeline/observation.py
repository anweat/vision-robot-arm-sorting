"""Bounded simulation candidate for close views; reuse the existing path-checked look pose.

A single-view block is never deleted solely because a second observation failed.
Unresolved objects remain uncertain. No alternative-azimuth search or four-layer extension.
"""
import copy
import json
import math
from pathlib import Path
import time


def weak(cube):
    detector=cube.get('detector') or {}
    return ((cube.get('checks') or {}).get('result') in ('no roi','conflict')
            or cube.get('coverage',0)<.98 or cube.get('score',0)<.4
            or bool(detector.get('approx')) or detector.get('views') == 1)


def refine_bounded(folder, scene, session, options):
    from flow.refine_options import validate
    import run as R
    import console_grasp as G
    config=validate(options)
    folder=Path(folder)
    old_needs,old_look=R.needs_refine,G.look_pose
    used=set();attempts={};total=0;rounds=[]
    def identity(c):
        return tuple(round(float(v)/2)*2 for v in c['map_cm'])
    def checked_pose(*args,**kwargs):
        pose=old_look(*args,**kwargs)
        key=tuple(round(float(v)) for v in pose)
        if key in used:
            raise G.ConsoleError('already used inspection pose; keep uncertain')
        used.add(key)
        return pose
    try:
        G.look_pose=checked_pose
        for number in range(1,config['rounds']+1):
            selected=[c for c in scene['cubes'] if config['mode']=='all' or weak(c)]
            selected=copy.deepcopy(selected)
            if not selected or total>=config['max_views']:break
            added=0
            for cube in selected:
                if total>=config['max_views']:break
                key=identity(cube)
                if attempts.get(key,0)>=config['rounds']:continue
                bx,by=G.map_to_base(*(v/100 for v in cube['map_cm']))
                if math.hypot(bx,by)<=.145:continue
                attempts[key]=attempts.get(key,0)+1
                R.needs_refine=lambda c,xy=cube['map_cm']: math.dist(c['map_cm'],xy)<.8
                before=len(json.loads((folder/'views.json').read_text(encoding='utf-8')))
                scene=R.refine(folder,scene,session)
                count=len(json.loads((folder/'views.json').read_text(encoding='utf-8')))-before
                if count>1:raise RuntimeError('one candidate unexpectedly produced multiple views')
                total+=count;added+=count
                R.use_registration(scene['registration'])
            row=dict(round=number,views=added,states=dict(uncertain=sum(weak(c) for c in scene['cubes'])))
            rounds.append(row);G.log('observe_round',**row)
            if not added:break
    finally:
        R.needs_refine=old_needs;G.look_pose=old_look
    for cube in scene['cubes']:
        cube['confirmation']='uncertain' if weak(cube) else 'confirmed'
        cube['position_source']='scan'
        if cube['confirmation']=='confirmed':cube['last_seen_at']=time.time()
    report=dict(config=config,rounds=rounds,added_views=total,scene=scene,
                limits=['No deletion without independent visibility/occlusion evidence.',
                        'Known towers must be supplied as obstacles before capture; no fourth-layer inference.'])
    (folder/'bounded_observation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    (folder/'scene.json').write_text(json.dumps(scene,ensure_ascii=False,indent=2),encoding='utf-8')
    return scene


def reconcile_towers(observed, previous, tower):
    """Retain execution geometry; a detection at the known footprint is evidence, not a new table block."""
    scene=copy.deepcopy(observed)
    known=[copy.deepcopy(o) for o in previous.get('objects',[]) if o.get('name') in tower]
    if not known:return scene
    footprint=known[0]['centre_m']
    scene['objects']=[o for o in scene['objects'] if o.get('kind')!='block' or math.dist(o['centre_m'][:2],footprint[:2])>.02]
    reserved={o['name'] for o in known}
    occupied=reserved | {o['name'] for o in scene['objects']}
    for obj in scene['objects']:
        if obj['name'] in reserved:
            name='observed_'+obj['name']
            while name in occupied:name='observed_'+name
            obj['name']=name;occupied.add(name)
    for obj in known:
        obj.update(position_source='execution',confirmation='uncertain')
        scene['objects'].append(obj)
    for index,obj in enumerate(scene['objects'],1):obj['id']=index
    return scene
