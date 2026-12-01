"""Shared category-to-physical-bin routing. Four-bin designs keep their native categories."""
import json
from pathlib import Path

CONFIG = Path(__file__).resolve().parents[2] / 'config/sorting.json'


def routes(design):
    config = json.loads(CONFIG.read_text(encoding='utf-8'))
    mapping = config.get('bins', {}).get('category_to_bin', {}).get(design)
    if mapping is not None and (not isinstance(mapping, dict) or
                               any(type(n) is not int or not 1 <= n <= 4 for n in mapping.values())):
        raise ValueError('category_to_bin must map categories to bin numbers 1..4')
    return mapping


def scene_bin(objects, category):
    bins = [o for o in objects if o.get('kind') == 'bin']
    for design in dict.fromkeys(b.get('design') for b in bins):
        mapping = routes(design)
        if mapping is not None:
            number = mapping.get(category)
            return next((b for b in bins if b.get('design') == design and b.get('name') == f'bin{number}'), None)
    return next((b for b in bins if category and b.get('class') == category), None)


def capacity():
    return len(json.loads(CONFIG.read_text(encoding='utf-8'))['bins']['slots_cm'])
