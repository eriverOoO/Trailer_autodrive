"""Lossless export and import for the official PointDiT wild-image command."""
from pathlib import Path
import argparse
import numpy as np
from PIL import Image


def export(sensors, rgb_dir):
    for sensor in sorted(sensors.glob('*.npz')):
        folder = rgb_dir/sensor.stem
        folder.mkdir(parents=True, exist_ok=True)
        with np.load(sensor) as recording:
            for i, rgb in enumerate(recording['rgb']):
                Image.fromarray(rgb).save(folder/f'{i:04}.png')


def collect(sensors, raw, output):
    output.mkdir(parents=True, exist_ok=True)
    for sensor in sorted(sensors.glob('*.npz')):
        with np.load(sensor) as recording:
            n = len(recording['rgb'])
        points = [np.load(raw/sensor.stem/f'{i:04}_pointcloud_pred.npy') for i in range(n)]
        np.savez_compressed(output/sensor.name, points=np.asarray(points))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['export', 'collect'])
    p.add_argument('sensors', type=Path)
    p.add_argument('directory', type=Path)
    p.add_argument('--output', type=Path)
    a = p.parse_args()
    if a.action == 'export':
        export(a.sensors, a.directory)
    elif a.output is None:
        p.error('--output is required for collect')
    else:
        collect(a.sensors, a.directory, a.output)
