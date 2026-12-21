"""Offline, read-only: localize parts in a pulled snapshot with the 12-16 inventory() and check base goals.

  scene65.py <snapshot_dir>
Uses 成果展示/Isaac_EX001搭塔 modules (tower_cycle.inventory, tower_support.decode_depth) unchanged.
"""
import json
import os
import sys
from pathlib import Path

import numpy as np

W = Path(r'CONFIGURE_LOCAL_PATH')
ISAAC = W / '成果展示' / 'Isaac_EX001搭塔'
sys.path.insert(0, str(ISAAC))
os.chdir(ISAAC)
from tower_cycle import inventory  # noqa: E402
from tower_support import decode_depth  # noqa: E402

GOALS = {'left_base': [0.69, 0.15], 'right_base': [0.69, -0.15]}
SOURCE_1216 = {'left_base': [0.736, 0.297], 'right_base': [0.702, -0.342]}


def mm(a, b):
    return float(np.linalg.norm(np.subtract(a, b)) * 1000)


def main(snap):
    snap = Path(snap)
    head = (snap / 'head.jpg').read_bytes()
    dep = decode_depth((snap / 'depth.bin').read_bytes())
    floor, objs = inventory(head, dep)
    print('floor_z', round(float(floor), 4))
    for o in objs:
        print('{:<8} center={} axis={} support_z={:.4f} method={}'.format(
            o['kind'], np.round(o['center'], 3).tolist(), np.round(o['axis'], 3).tolist(),
            float(o['support_z']), o.get('method')))
    posts = [o for o in objs if o['kind'] == 'post']
    pick = {}
    for sign, side in ((1, 'left'), (-1, 'right')):
        cand = sorted([p for p in posts if sign * p['center'][1] > 0], key=lambda p: p['center'][0])
        print(f'{side}: {len(cand)} posts')
        if cand:
            pick[side + '_base'] = cand[0]
    rep = {}
    for name, goal in GOALS.items():
        others = [(o['kind'], mm(o['center'], goal)) for o in objs if o is not pick.get(name)]
        near = min(others, key=lambda t: t[1]) if others else None
        src = pick.get(name)
        rep[name] = dict(goal=goal, nearest_other=near, zone_clear_85mm=bool(near and near[1] > 85),
                         source=None if src is None else np.round(src['center'], 3).tolist(),
                         source_shift_vs_1216_mm=None if src is None else round(mm(src['center'], SOURCE_1216[name]), 1))
    print(json.dumps(rep, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
