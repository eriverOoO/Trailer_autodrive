"""Replay immutable matched sensor files, then score using separate truth files."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import cv2
from scipy.ndimage import binary_dilation, label as label_components
from scipy.optimize import linear_sum_assignment

from perception import Layers, calibration, point_shape, update_pose
from scene import LIDAR, ORIGIN, RES, SHAPE
from camera_perception_pkg.ride_on_detector import RideOnOnnxDetector

ARMS = 'ABCDE'
YY, XX = np.indices(SHAPE)
X, Y = ORIGIN[:, None, None] + RES*(np.array([XX, YY])+.5)
ROI = (X >= 0.) & (X <= 8.35) & (Y >= .55) & (Y <= 3.0)


def read_prediction(folder, name):
    if folder is None or not (folder/name).is_file():
        return None
    with np.load(folder/name) as data:
        return {key: data[key] for key in data.files}


def replay(sensor, arm, detections, detector_ms, prediction, require_camera=True):
    rng_status = []
    pose = sensor['initial'].copy()
    path = []
    layer = Layers(.30 if arm == 'E' else LIDAR[2], arm != 'A')
    latencies, snapshots = [], []
    for i, image in enumerate(sensor['rgb']):
        start = time.perf_counter()
        pose = update_pose(pose, sensor['odo'][i], sensor['gyro'][i], float(sensor['dt']))
        scan = sensor['scans'][i, int(arm == 'E')]
        points = None
        if prediction is not None:
            inp = point_shape(prediction['points'][i])
            if arm == 'C':
                try:
                    scale, shift, residual, n = calibration(scan, inp)
                    points = inp*scale + shift
                    rng_status.append(dict(frame=i, scale=scale, shift=shift.tolist(),
                                           heldout_p80_m=residual, inliers=n))
                except ValueError as err:
                    rng_status.append(dict(frame=i, rejected=str(err)))
            else:
                points = inp
        layer.integrate(pose, scan, detections[i] if arm != 'A' else (), inferred=points)
        # Execute the same detector on each successive map. Three compatible
        # observations are required to hand a target to the planner.
        observation = layer.detect(sensor['initial'][:3], require_camera and arm != 'A')
        snapshots.append(observation)
        path.append(pose)
        inference = detector_ms[i] if arm != 'A' else 0.
        if prediction is not None and 'elapsed_ms' in prediction:
            inference += float(prediction['elapsed_ms'][i])
        latencies.append((time.perf_counter()-start)*1000 + inference)
    return layer, np.array(path), snapshots, np.array(latencies), rng_status


def evaluate(layer, path, snapshots, truth, prediction):
    data, ai = layer.arrays()
    occupied = (data >= 50) | ai
    truth_cells = np.zeros(SHAPE, dtype=bool)
    objects = {}
    for a, b, _, d, e, _, label in truth['boxes']:
        mask = (X >= a) & (X <= d) & (Y >= b) & (Y <= e)
        truth_cells |= mask
        if label:
            objects[int(label)] = objects.get(int(label), np.zeros(SHAPE, bool)) | mask
    bound = binary_dilation(truth_cells, iterations=3)
    found = sum(int(np.count_nonzero(occupied & binary_dilation(mask, iterations=2)) >= 3)
                for mask in objects.values())
    false = int(np.count_nonzero(occupied & ROI & ~bound))
    opportunities = int(np.count_nonzero(ROI & ~bound))
    clustered, count = label_components(binary_dilation(occupied & ROI, iterations=2))
    component_centers = []
    for i in range(1, count+1):
        m = occupied & (clustered == i)
        if 3 <= m.sum() and np.ptp(X[m]) < 1.7 and np.ptp(Y[m]) < 1.2:
            component_centers.append([X[m].mean(), Y[m].mean()])
    object_centers = []
    for vehicle_id in (1, 2):
        group = truth['boxes'][truth['boxes'][:, -1] == vehicle_id]
        object_centers.append((group[:, :2].min(0)+group[:, 3:5].max(0))/2)
    matched_center_errors = np.empty(0)
    if component_centers:
        distances = np.linalg.norm(np.array(component_centers)[:, None]-object_centers, axis=2)
        lhs, rhs = linear_sum_assignment(distances)
        errs = distances[lhs, rhs]
        matched_center_errors = errs[errs <= .55]
    truth_pose = truth['pose']
    error = path[:, :2] - truth_pose[:, :2]

    def framewise_delta(poses):
        dx, dy = np.diff(poses[:, :2], axis=0).T
        c, s = np.cos(poses[:-1, 2]), np.sin(poses[:-1, 2])
        return np.c_[c*dx+s*dy, -s*dx+c*dy]

    rpe_xy = framewise_delta(path)-framewise_delta(truth_pose)
    delta_yaw = np.diff(path[:, 2])-np.diff(truth_pose[:, 2])
    delta_yaw = (delta_yaw+np.pi) % (2*np.pi)-np.pi
    target = snapshots[-1].target
    real_length = truth['bay'][1]-truth['bay'][0]
    output = dict(obstacles_found=found, obstacles_total=len(objects),
                  obstacle_recall=found/len(objects), false_cells=false,
                  negative_cells=opportunities, false_cell_rate=false/opportunities,
                  vehicle_final_xy_error_m=float(np.linalg.norm(error[-1])),
                  ate_xy_rmse_m=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
                  rpe_xy_rmse_m=float(np.sqrt(np.mean(np.sum(rpe_xy**2, axis=1)))),
                  rpe_yaw_rmse_deg=float(np.rad2deg(np.sqrt(np.mean(delta_yaw**2)))),
                  bay_length_error_m=abs(target.length-real_length) if target else None,
                  bay_depth_error_m=abs(target.width-(truth['bay'][3]-truth['bay'][2])) if target else None,
                  bay_frame_confirmed=bool(target), camera_pair_confirmed=snapshots[-1].camera_confirmed,
                  ai_occupied_cells=int(ai.sum()), parked_vehicles_localized=len(matched_center_errors),
                  parked_vehicle_center_error_m=float(matched_center_errors.mean())
                  if len(matched_center_errors) else None, reason=snapshots[-1].reason)
    if prediction is not None:
        # Predictions saved by replay can be scored here after fitting. MoGe
        # depth is camera Z in metres. The simulator's RGB truth depth is Z too.
        estimated_depth = prediction[..., 2]
        valid = np.isfinite(estimated_depth) & np.isfinite(truth['depth'])
        output['depth_valid_fraction'] = float(np.count_nonzero(valid)/max(1, np.isfinite(truth['depth']).sum()))
        if np.any(valid):
            output['depth_mae_m'] = float(np.mean(abs(estimated_depth[valid]-truth['depth'][valid])))
    return output


def stable_target(snapshots):
    targets = [o.target for o in snapshots[-3:]]
    if not all(t is not None for t in targets):
        return None
    last = targets[-1]
    if any(np.linalg.norm(t.center-last.center) > .25 or abs(t.length-last.length) > .25
           for t in targets[:-1]):
        return None
    return last


METRICS = ('obstacles_found obstacles_total obstacle_recall false_cells negative_cells false_cell_rate '
           'vehicle_final_xy_error_m ate_xy_rmse_m rpe_xy_rmse_m rpe_yaw_rmse_deg bay_length_error_m bay_depth_error_m '
           'bay_frame_confirmed stable_bay camera_pair_confirmed ai_occupied_cells yolo_boxes '
           'parked_vehicles_localized parked_vehicle_center_error_m '
           'fps_serial inference_p50_ms inference_p95_ms latency_p50_ms latency_p95_ms '
           'gpu_peak_mib depth_valid_fraction depth_mae_m reason').split()


def run(dataset, output, yolo, pointdit, moge, camera_policy):
    output.mkdir(parents=True, exist_ok=True)
    (output/'layers').mkdir(exist_ok=True)
    detector = RideOnOnnxDetector(yolo)
    detector.detect(np.zeros((192, 256, 3), np.uint8))
    rows = []
    for file in sorted((dataset/'sensors').glob('*.npz')):
        scene, seed = file.stem.rsplit('_', 1)
        with np.load(file) as raw:
            sensor = dict(raw)
        boxes, detector_ms = [], []
        for image in sensor['rgb']:
            start = time.perf_counter()
            boxes.append(detector.detect(cv2.cvtColor(image, cv2.COLOR_RGB2BGR)))
            detector_ms.append((time.perf_counter()-start)*1000)
        np.savez_compressed(output/'layers'/f'{file.stem}_boxes.npz',
                            **{str(i): np.array([(*cv2.boundingRect(c.contour), c.confidence) for c in cs])
                               for i, cs in enumerate(boxes)})
        results = {}
        for arm in ARMS:
            key = dict(scenario=scene, seed=int(seed), arm=arm, status='executed')
            prediction = read_prediction({'C': pointdit, 'D': moge}.get(arm), file.name)
            if arm in 'CD' and prediction is None:
                rows.append(dict(**(key | {'status': 'unverified'}),
                                 reason='DINOv3 checkpoint access or PointDiT prediction missing' if arm == 'C'
                                 else 'MoGe-2 prediction missing'))
                continue
            results[arm] = key, prediction, replay(sensor, arm, boxes, detector_ms, prediction, camera_policy == 'required')

        # Scoring loads truth only after all estimates for this paired scene exist.
        with np.load(dataset/'truth'/file.name) as raw:
            truth = dict(raw)
        for arm, (key, prediction, (layer, path, snapshots, timing, fit)) in results.items():
            depths = None
            if arm == 'D':
                depths = prediction['points']
            if arm == 'C':
                depths = np.full((*sensor['rgb'].shape[:3], 3), np.nan, dtype=float)
                for entry in fit:
                    if 'scale' in entry:
                        i = entry['frame']
                        depths[i] = point_shape(prediction['points'][i])*entry['scale']+entry['shift']
                (output/'layers'/f'{file.stem}_C_calibration.json').write_text(json.dumps(fit, indent=2))
            metrics = evaluate(layer, path, snapshots, truth, depths)
            data, ai = layer.arrays()
            bay = stable_target(snapshots)
            estimated = np.r_[bay.center, bay.heading, bay.length, bay.width] if bay else np.zeros(0)
            np.savez_compressed(output/'layers'/f'{file.stem}_{arm}.npz',
                                lidar_map=data, ai_layer=ai, pose=path, target=estimated)
            model_times = np.asarray(detector_ms) if arm != 'A' else np.zeros(len(timing))
            if prediction is not None:
                model_times = (model_times + prediction['elapsed_ms'] if 'elapsed_ms' in prediction
                               else None)
            rows.append(dict(**key, **metrics, stable_bay=bool(bay),
                             yolo_boxes=sum(map(len, boxes)) if arm != 'A' else 0,
                             fps_serial=1000/np.mean(timing) if model_times is not None else None,
                             latency_p50_ms=np.median(timing) if model_times is not None else None,
                             latency_p95_ms=np.quantile(timing, .95) if model_times is not None else None,
                             inference_p50_ms=np.median(model_times) if model_times is not None else None,
                             inference_p95_ms=np.quantile(model_times, .95) if model_times is not None else None,
                             gpu_peak_mib=float(prediction['gpu_peak_bytes'])/2**20
                             if prediction is not None and 'gpu_peak_bytes' in prediction
                             else 0 if arm in 'ABE' else None))
        print(file.stem, ', '.join(f'{a}: {r[2][2][-1].reason}' for a, r in results.items()), flush=True)
    with (output/'offline.csv').open('w', newline='') as file:
        writer = csv.DictWriter(file, ['scenario', 'seed', 'arm', 'status', *METRICS], lineterminator='\n')
        writer.writeheader()
        writer.writerows(sorted(rows, key=lambda r: (r['scenario'], r['seed'], r['arm'])))
    (output/'yolo.json').write_text(json.dumps({
        'checkpoint': str(yolo), 'sha256': hashlib.sha256(yolo.read_bytes()).hexdigest(),
        'provider': 'CPUExecutionProvider', 'confidence': .65, 'camera_policy': camera_policy}, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--yolo', type=Path, required=True)
    p.add_argument('--pointdit', type=Path)
    p.add_argument('--moge', type=Path)
    p.add_argument('--camera-policy', choices=['required', 'corroborate'], default='required')
    a = p.parse_args()
    run(a.dataset, a.output, a.yolo, a.pointdit, a.moge, a.camera_policy)
