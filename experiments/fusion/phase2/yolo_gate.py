"""YOLO gating check (brief item 6): does the existing ride-on detector see the SIMULATED
vehicles reliably? Uses truth instance masks (evaluation only).

A frame is 'positive' when ride-on pixels (body + seat) cover >= 3 % of the image; it is a hit
when a detector box overlaps the true ride-on pixels with IoU >= 0.3 (boxes vs mask bbox).
Reported at the field threshold 0.65 and the README evaluation threshold 0.25.
"""
from pathlib import Path
import argparse
import csv
import json

import numpy as np


def iou(a, b):
    ax0, ay0, aw, ah = a
    bx0, by0, bx1, by1 = b
    ix = max(0, min(ax0 + aw, bx1) - max(ax0, bx0))
    iy = max(0, min(ay0 + ah, by1) - max(ay0, by0))
    inter = ix * iy
    return inter / (aw * ah + (bx1 - bx0) * (by1 - by0) - inter + 1e-9)


def gate(run, thr):
    t = np.load(run / 'truth.npz')
    names = list(t['part_names'])
    ride = [i + 1 for i, n in enumerate(names) if n.startswith('rideon')]
    dets = json.loads((run / 'sensors/yolo.json').read_text())['detections']
    tp = fn = fp_frames = neg = pos = 0
    for k, ids in enumerate(t['ids']):
        m = np.isin(ids, ride)
        boxes = [b['box'] for b in dets[k] if b['confidence'] >= thr]
        if m.mean() >= .03:
            pos += 1
            ys, xs = np.nonzero(m)
            ref = (xs.min(), ys.min(), xs.max() + 1, ys.max() + 1)
            if any(iou(b, ref) >= .3 for b in boxes):
                tp += 1
            else:
                fn += 1
        elif m.mean() < .002:
            neg += 1
            fp_frames += bool(boxes)
    return dict(run=run.name, scenario=run.name.rsplit('_', 1)[0], thr=thr, positive_frames=pos, hits=tp,
                recall=tp / pos if pos else None, negative_frames=neg, false_positive_frames=fp_frames,
                fp_rate=fp_frames / neg if neg else None)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out', type=Path)
    p.add_argument('--runs', nargs='+', type=Path, required=True)
    a = p.parse_args()
    rows = [gate(r, thr) for r in a.runs for thr in (.65, .25)]
    with a.out.open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()})
