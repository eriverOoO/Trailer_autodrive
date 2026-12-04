"""Summarize paired outcomes and create comparison/failure figures."""
from pathlib import Path
from collections import Counter, defaultdict
import argparse
import csv
import math

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, Rectangle
import numpy as np

from scene import ORIGIN, SHAPE, RES, SCENARIOS

ARMS = 'ABCDE'


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def save_csv(path, data):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, list(data[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(data)


def mean(data, key):
    values = [float(r[key]) for r in data if r[key] != '']
    return float(np.mean(values)) if values else None


def boolean_mean(data, key):
    values = [r[key] == 'True' for r in data if r[key] != '']
    return float(np.mean(values)) if values else None


def summarize(offline, closed):
    result = []
    for scenario in [*SCENARIOS, 'ALL']:
        for arm in ARMS:
            off = [r for r in offline if r['arm'] == arm and r['status'] == 'executed'
                   and (scenario == 'ALL' or r['scenario'] == scenario)]
            on = [r for r in closed if r['arm'] == arm and r['status'] == 'executed'
                  and (scenario == 'ALL' or r['scenario'] == scenario)]
            moved = [r for r in on if r['moved'] == '1']
            found = sum(int(r['obstacles_found']) for r in off)
            total = sum(int(r['obstacles_total']) for r in off)
            neg = sum(int(r['negative_cells']) for r in off)
            fp = sum(int(r['false_cells']) for r in off)
            result.append(dict(scenario=scenario, arm=arm, offline_executed=len(off),
                               closed_loop_executed=len(on), closed_loop_moved=len(moved),
                               obstacles_found=found if off else None, obstacles_total=total if off else None,
                               obstacle_recall=found/total if total else None,
                               false_cells=fp if off else None, false_cell_rate=fp/neg if neg else None,
                               stable_bay_rate=boolean_mean(off, 'stable_bay'),
                               bay_length_mae_m=mean(off, 'bay_length_error_m'),
                               bay_depth_mae_m=mean(off, 'bay_depth_error_m'),
                               vehicle_final_xy_error_m=mean(off, 'vehicle_final_xy_error_m'),
                               parked_vehicle_center_mae_m=mean(off, 'parked_vehicle_center_error_m'),
                               parked_vehicles_localized=sum(int(r['parked_vehicles_localized']) for r in off)
                               if off else None,
                               ate_xy_rmse_m=mean(off, 'ate_xy_rmse_m'),
                               rpe_xy_rmse_m=mean(off, 'rpe_xy_rmse_m'),
                               rpe_yaw_rmse_deg=mean(off, 'rpe_yaw_rmse_deg'),
                               fps_serial=mean(off, 'fps_serial'),
                               mean_inference_p50_ms=mean(off, 'inference_p50_ms'),
                               mean_inference_p95_ms=mean(off, 'inference_p95_ms'),
                               mean_total_p95_ms=mean(off, 'latency_p95_ms'),
                               gpu_peak_mib=max((float(r['gpu_peak_mib']) for r in off if r['gpu_peak_mib']), default=None),
                               depth_mae_m=mean(off, 'depth_mae_m'),
                               depth_valid_fraction=mean(off, 'depth_valid_fraction'),
                               parking_success_rate=mean(on, 'parking_success'),
                               collision_rate_when_moved=mean(moved, 'collision'),
                               mean_min_clearance_m_when_moved=mean(moved, 'minimum_clearance_m')))
    return result


def paired(offline, closed):
    output = []
    rng = np.random.default_rng(710)
    for baseline, experimental in [('A','B'), ('B','C'), ('B','D'), ('B','E')]:
        for metric, source in [('obstacle_recall',offline), ('false_cell_rate',offline),
                               ('stable_bay',offline), ('latency_p95_ms',offline),
                               ('parking_success',closed)]:
            def index(arm):
                return {(r['scenario'], r['seed']): r[metric] for r in source
                        if r['arm'] == arm and r['status'] == 'executed' and r[metric] != ''}
            a, b = index(baseline), index(experimental)
            groups = defaultdict(list)
            for key in sorted(a.keys() & b.keys()):
                def numeric(value):
                    return float(value == 'True') if value in ('True', 'False') else float(value)
                groups[key[1]].append(numeric(b[key])-numeric(a[key]))
            seed_effects = [np.mean(v) for v in groups.values()]
            samples = rng.choice(seed_effects, size=(10000, len(groups)), replace=True).mean(axis=1) if groups else []
            output.append(dict(baseline=baseline, arm=experimental, metric=metric,
                               paired_trials=sum(map(len, groups.values())), seed_blocks=len(groups),
                               mean_delta=float(np.mean(seed_effects)) if groups else None,
                               bootstrap_low=float(np.quantile(samples,.025)) if groups else None,
                               bootstrap_high=float(np.quantile(samples,.975)) if groups else None))
    return output


def compare(summary, output):
    scenarios = [r for r in summary if r['scenario'] != 'ALL']
    metrics = [('obstacle_recall','Obstacle recall'), ('false_cell_rate','False positive cells'),
               ('stable_bay_rate','Stable bay'), ('parking_success_rate','Parking success')]
    fig, axes = plt.subplots(2, 2, figsize=(13, 7), sharex=True)
    xpos = np.arange(len(SCENARIOS))
    colors = {'A': '#1769aa', 'B': '#e1812c', 'C': '#8a8a8a', 'D': '#c33e39', 'E': '#3c8a62'}
    for ax, (key, title) in zip(axes.flat, metrics):
        for i, arm in enumerate(ARMS):
            values = [next(r[key] for r in scenarios if r['scenario'] == scene and r['arm'] == arm)
                      for scene in SCENARIOS]
            valid = np.array([v is not None for v in values])
            ys = [100*v for v in values if v is not None]
            xp = xpos + (i-2)*.16
            ax.bar(xp[valid], ys, .15, color=colors[arm])
            zeros = valid & np.array([v == 0 for v in values])
            ax.scatter(xp[zeros], np.zeros(zeros.sum()), color=colors[arm], s=9, clip_on=False)
            if not valid.all():
                ax.scatter(xp[~valid], np.zeros((~valid).sum()), color=colors[arm], marker='x', s=16, clip_on=False)
        ax.set_title(title)
        ax.set_ylabel('%')
        ax.set_ylim(0, ax.get_ylim()[1] if key == 'false_cell_rate' else 106)
        ax.set_xticks(xpos, SCENARIOS, rotation=24, ha='right')
        ax.grid(axis='y', alpha=.25)
    axes.flat[0].legend(handles=[Patch(color=colors[a], label=a) for a in ARMS],
                        ncol=5, loc='upper right')
    fig.suptitle('Matched pilot scenarios · 3 seeds each · × unverified')
    fig.tight_layout()
    fig.savefig(output/'comparison.png', dpi=135)
    plt.close(fig)


def failure(dataset, results, output):
    for key in ('cones_101', 'low_car_101', 'reflective_101'):
        with np.load(dataset/'sensors'/f'{key}.npz') as sensor, np.load(dataset/'truth'/f'{key}.npz') as gt:
            frame = int(np.argmax(np.count_nonzero(gt['ids'], axis=(1,2))))
            img = sensor['rgb'][frame]
            gt_boxes = gt['boxes'].copy()
            actual_z = gt['depth'][frame]
        with np.load(dataset/'moge'/f'{key}.npz') as prediction:
            z = prediction['points'][frame, ..., 2]
        fig, axes = plt.subplots(2, 3, figsize=(13, 7))
        axes[0,0].imshow(img)
        axes[0,0].set_title(f'Input RGB, frame {frame}')
        for ax, depths, title in [(axes[0,1], actual_z, 'Evaluation depth (m)'),
                                   (axes[0,2], z, 'MoGe-2 predicted Z (m)')]:
            ax.imshow(np.where(np.isfinite(depths), depths, np.nan), vmin=0., vmax=6., cmap='viridis')
            ax.set_title(title)
        for ax in axes[0]:
            ax.axis('off')
        for ax, arm in zip(axes[1], 'BDE'):
            with np.load(results/'layers'/f'{key}_{arm}.npz') as layer:
                lid, ai, xy = layer['lidar_map'], layer['ai_layer'], layer['pose'][:, :2]
            py, px = np.where(lid >= 50)
            ay, axx = np.where(ai)
            ax.scatter(ORIGIN[0]+(px+.5)*RES, ORIGIN[1]+(py+.5)*RES, s=3, c='black', label='LiDAR')
            if len(ay):
                ax.scatter(ORIGIN[0]+(axx+.5)*RES, ORIGIN[1]+(ay+.5)*RES, s=5, c='red', label='AI only layer')
            ax.plot(xy[:, 0], xy[:, 1], color='tab:blue', lw=1, label='Estimated path')
            for a, b, _, d, e, _, label in gt_boxes:
                if label:
                    ax.add_patch(Rectangle((a,b),d-a,e-b,fill=False,ec='tab:green',lw=.9))
            ax.set(xlim=(0,8.4), ylim=(-.35,3.), aspect='equal', title=f'{arm}: evaluated object outlines in green')
            ax.legend(loc='upper right', fontsize=7)
        fig.tight_layout()
        fig.savefig(output/f'failure_{key}.png', dpi=130)
        plt.close(fig)


def run(dataset, results, output):
    output.mkdir(parents=True, exist_ok=True)
    offline, closed = (rows(results/f'{phase}.csv') for phase in ('offline','closed_loop'))
    summary = summarize(offline, closed)
    save_csv(output/'comparison_by_scenario.csv', summary)
    save_csv(output/'paired_bootstrap.csv', paired(offline, closed))
    compare(summary, output)
    failure(dataset, results, output)
    for arm in ARMS:
        print(arm, Counter(r['reason'].split(':')[0] for r in closed if r['arm'] == arm))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset', type=Path)
    p.add_argument('results', type=Path)
    p.add_argument('output', type=Path)
    a = p.parse_args()
    run(a.dataset, a.results, a.output)
