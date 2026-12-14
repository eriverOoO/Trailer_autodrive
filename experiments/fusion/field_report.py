"""Visual review on real bag frames, without location/obstacle ground truth."""
from pathlib import Path
import argparse
import csv
import time

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import perception  # Load project package paths.
from camera_perception_pkg.ride_on_detector import RideOnOnnxDetector


def run(sensors, moge, yolo, output):
    detector = RideOnOnnxDetector(yolo)
    with np.load(sensors) as s, np.load(moge) as d:
        rows, panels = [], []
        for i, image in enumerate(s['rgb']):
            before = time.perf_counter()
            detections = detector.detect(cv2.cvtColor(image, cv2.COLOR_RGB2BGR))
            duration = (time.perf_counter()-before)*1000
            z = d['points'][i, ..., 2]
            valid = np.isfinite(z) & (z > 0)
            finite_scan = s['scans'][i, np.isfinite(s['scans'][i])]
            rgb_stamp = int(s['rgb_stamp_ns'][i])
            scan_stamp = int(s['scan_stamp_ns'][i])
            rows.append(dict(frame=i, rgb_stamp_ns=rgb_stamp, scan_stamp_ns=scan_stamp,
                             scan_lag_ms=(rgb_stamp-scan_stamp)/1e6, lidar_hits=len(finite_scan),
                             yolo_boxes=len(detections), yolo_ms=duration,
                             moge_ms=float(d['elapsed_ms'][i]), depth_valid_fraction=float(valid.mean()),
                             predicted_z_median_m=float(np.median(z[valid])) if valid.any() else None,
                             status='unlabeled_no_geometric_scoring'))
            marked = image.copy()
            for item in detections:
                cv2.polylines(marked, [item.contour], True, (255, 46, 46), 3)
            panels.append((marked, np.where(valid, z, np.nan)))
        output.mkdir(parents=True, exist_ok=True)
        with (output/'field_sample.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, list(rows[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(rows)
        indexes = list(dict.fromkeys((0, len(rows)//3, len(rows)*2//3, len(rows)-1)))
        fig, axes = plt.subplots(len(indexes), 2, figsize=(10, len(indexes)*2.15), squeeze=False)
        for i, (left, right) in zip(indexes, axes):
            image, depth = panels[i]
            left.imshow(image)
            left.set_title(f'Recorded RGB · YOLO boxes: {rows[i]["yolo_boxes"]}')
            right.imshow(depth, cmap='viridis', vmin=0, vmax=8)
            right.set_title('MoGe-2 predicted camera Z (0–8 m)')
            left.axis('off')
            right.axis('off')
        fig.tight_layout()
        fig.savefig(output/'field_predictions.png', dpi=115)
        plt.close(fig)
        print(f'{len(rows)} RGB inputs, {sum(r["yolo_boxes"] for r in rows)} YOLO detections')
        print('MoGe-2 median ms', np.median([r['moge_ms'] for r in rows]))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('sensors', 'moge', 'yolo', 'output'):
        p.add_argument(name, type=Path)
    a = p.parse_args()
    run(a.sensors, a.moge, a.yolo, a.output)
