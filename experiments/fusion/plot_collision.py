"""Plot the simulated cone contact with the actual vehicle footprints."""
from pathlib import Path
import argparse
import sys

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np

from scene import CONFIG, ORIGIN, RES
import perception  # Load the project model import paths.

sys.path.insert(0, str(CONFIG.parents[1]/'real_vehicle_bridge'))
from real_vehicle_bridge.geometry import VehicleGeometry
from tractor_trailer_model import Footprints


def plot(dataset, results, output):
    key = 'cones_101'
    vehicle = VehicleGeometry(str(CONFIG/'vehicle_geometry.yaml'))
    footprints = Footprints(*vehicle.polygons(), vehicle.model())
    with np.load(dataset/'truth'/f'{key}.npz') as gt:
        boxes = gt['boxes']
        x0, x1, y0, y1 = gt['bay']
    with np.load(results/'layers'/f'{key}_A_closed.npz') as data:
        states = data['simulation_pose']
    with np.load(results/'layers'/f'{key}_A.npz') as data:
        occupied = data['lidar_map'] >= 50
    cone = boxes[np.flatnonzero(boxes[:, -1] == 3)[0]]
    a,b,_,d,e,_,_ = cone
    cone_poly = np.array([[a,b], [d,b], [d,e], [a,e]], np.float32)
    index = next(i for i, q in enumerate(states) if any(
        cv2.intersectConvexConvex(cone_poly, body.astype(np.float32))[0] > 0
        for body in footprints.world(q)))
    fig, ax = plt.subplots(figsize=(10, 4))
    py, px = np.where(occupied)
    ax.scatter(ORIGIN[0]+(px+.5)*RES, ORIGIN[1]+(py+.5)*RES, c='black', s=6, label='Measured LiDAR cells')
    ax.plot(states[:index+1, 0], states[:index+1, 1], color='tab:blue', label='True axle trajectory (evaluation)')
    ax.add_patch(Rectangle((x0,y0), x1-x0, y1-y0, fill=False, ec='tab:green', label='True bay (evaluation)'))
    ax.add_patch(Polygon(cone_poly, color='tab:orange', label='Cone (evaluation)'))
    for i, body in enumerate(footprints.world(states[index])):
        ax.add_patch(Polygon(body, color='tab:red', alpha=.45, label='Rig at first overlap' if not i else None))
    ax.set(xlim=(.5,8.7), ylim=(-.85,3.0), aspect='equal', xlabel='Forward (m)', ylabel='Left (m)',
           title='A · missed low cone · first physical overlap in the simulator')
    ax.legend(loc='lower left', ncol=2, fontsize=7)
    fig.tight_layout()
    fig.savefig(output, dpi=140)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('dataset', 'results', 'output'):
        p.add_argument(name, type=Path)
    a = p.parse_args()
    plot(a.dataset, a.results, a.output)
