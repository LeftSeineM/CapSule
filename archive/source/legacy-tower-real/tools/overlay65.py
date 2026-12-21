"""overlay65.py <snapshot_dir> [--out PNG]  Read-only: project the model TCP of both arms and the detected posts into head.jpg.

No robot connection, no motion. Default python (needs cv2).
Use: check by eye whether the model fingertip (circle) and the detected post (square) are where the real gripper and
post are in the picture.  Calibration check is the same projection applied to the posts: they must land on the real
wood in the image, otherwise the head camera calibration is not trustworthy for this snapshot.
The fingertip is mostly hidden behind the gripper body in the head view, so this cannot measure a few-cm lateral error;
it only catches gross mismatches.  Not validated on the robot.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

ORIG = Path.cwd()
W = Path(r'CONFIGURE_LOCAL_PATH')
os.chdir(W)  # tower_cycle reads .tmp/... by relative path at import time
sys.path[:0] = [str(W / '.tmp' / 'prove65-new0821'), str(W / '.tmp' / 'cap_cv'), str(W / '成果展示' / 'Isaac_EX001搭塔'),
                str(W / '.tmp'), str(W / '.tmp' / 'sdk-tower')]
import paths  # noqa: E402
import tower_cycle as T  # noqa: E402


def main(snap, out):
    snap = (ORIG / snap).resolve()
    out = (ORIG / out).resolve()
    C = T.CAL
    K, R, h = np.array(C['head_K']).reshape(3, 3), np.array(C['rotation']), np.array(C['head'])

    def px(p):
        c = R.T @ (np.asarray(p, float) - h)
        u = K @ c
        return int(round(u[0] / u[2])), int(round(u[1] / u[2]))

    img = cv2.imread(str(snap / 'head.jpg'))
    floor, objs = T.inventory((snap / 'head.jpg').read_bytes(), T.decode_depth((snap / 'depth.bin').read_bytes()))
    for o in objs:
        x, y = o['center']
        u, v = px([x, y, floor + o['dims'][2] / 2])
        cv2.rectangle(img, (u - 6, v - 6), (u + 6, v + 6), (0, 200, 255), 2)
        cv2.putText(img, o['kind'], (u + 8, v - 8), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 200, 255), 1)
        print('detected', o['kind'], [round(float(x), 3), round(float(y), 3)], 'pixel', (u, v))
    q = json.loads((snap / 'observe.json').read_text(encoding='utf-8'))['state']['q']
    for i, name in enumerate(('left', 'right')):
        p, r = paths.fk(i, np.array(q[6 * i:6 * i + 6]))
        u, v = px(p)
        cv2.circle(img, (u, v), 8, (0, 0, 255), 2)
        cv2.putText(img, name + ' TCP(model)', (u + 10, v + 14), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 255), 1)
        print(name, 'TCP', np.round(p, 3).tolist(), 'pixel', (u, v))
    cv2.imwrite(str(out), img)
    print('wrote', out)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('snap')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    main(a.snap, a.out or str(Path(a.snap) / 'overlay.png'))
