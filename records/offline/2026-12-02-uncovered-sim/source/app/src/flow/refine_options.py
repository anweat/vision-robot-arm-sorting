"""Standard-library validation shared by script checker and bounded observation."""
def validate(value):
    if not isinstance(value, dict) or set(value)-{'mode','rounds','max_views'}:
        raise ValueError('refine must be false/true/block or {mode, rounds, max_views}')
    if value.get('mode','weak') not in ('weak','all'):
        raise ValueError('refine mode must be weak/all')
    for key, default, maximum in [('rounds',2,2),('max_views',8,8)]:
        v=value.get(key,default)
        if type(v) is not int or not 1 <= v <= maximum:
            raise ValueError(f'refine {key} must be an integer from 1 to {maximum}')
    return dict(mode=value.get('mode','weak'),rounds=value.get('rounds',2),max_views=value.get('max_views',8))
