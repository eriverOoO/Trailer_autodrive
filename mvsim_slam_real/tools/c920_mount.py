"""Estimate C920 scan visibility without opening devices or publishing ROS messages."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

WORKSPACE = Path(__file__).resolve().parents[1]


def estimate(height_cm, pitch_deg):
    height, pitch = float(height_cm), float(pitch_deg)
    if not (0 < height < 100 and -90 < pitch < 90):
        raise ValueError('높이차는 0~100 cm 사이, 하향각은 -90~90° 사이로 입력하세요.')
    path = WORKSPACE/'src/mvsim_slam_real_bringup/config/c920_640x480_preview.template.json'
    data = json.loads(path.read_text(encoding='utf8'))
    data['assist_pair_selection'] = True
    data['left_mount_estimate'].update(height_below_lidar_m=height/100, pitch_deg=pitch)
    return data


def recorded_scans(bag):
    import rosbag2_py as ros
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    import yaml

    # Humble decompresses beside the input files. Keep recordings read-only.
    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['compression_mode'].lower() != 'file' or meta['compression_format'] != 'zstd':
        raise ValueError('Expected a file-compressed zstd rosbag')
    with tempfile.TemporaryDirectory() as temp:
        shutil.copy(bag/'metadata.yaml', temp)
        for name in meta['relative_file_paths']:
            if Path(name).name != name or not name.endswith('.zstd'):
                raise ValueError('Expected a local .zstd segment')
            (Path(temp)/name).symlink_to((bag/name).resolve(strict=True))
        reader = ros.SequentialCompressionReader()
        reader.open(ros.StorageOptions(uri=temp, storage_id=meta['storage_identifier']),
                    ros.ConverterOptions('cdr', 'cdr'))
        reader.set_filter(ros.StorageFilter(topics=['/scan']))
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            if topic == '/scan':
                scan = deserialize_message(raw, LaserScan)
                if scan.header.frame_id != 'laser_frame':
                    raise ValueError('Expected laser_frame')
                yield scan
        del reader


def sweep(scans):
    sys.path.insert(0, str(WORKSPACE/'src/camera_perception_pkg'))
    from camera_perception_pkg.parking_objects import ScanProjection

    # One fixed population across all poses. No class or camera detection implied.
    selected, beam_ids = [], []
    total = 0
    for scan in scans:
        total += 1
        r = np.asarray(scan.ranges, dtype=float)
        theta = scan.angle_min + np.arange(len(r))*scan.angle_increment
        mask = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        indices = np.flatnonzero(mask)
        r, theta = r[mask], theta[mask]
        x, y = r*np.cos(theta), r*np.sin(theta)
        keep = (np.abs(x) <= .20+1e-9) & (y >= .775) & (y <= 1.475)
        if keep.any():
            beam_ids.append(indices[keep])
            selected.append(np.column_stack((x[keep], y[keep])))
    if not selected:
        raise ValueError('No scan returns in the left-side sample region')
    xy = np.vstack(selected)
    print(f'{len(selected)}/{total} scans with {len(xy)} side returns')
    cuts = np.cumsum([len(i) for i in beam_ids])[:-1]
    print('height_cm pitch_deg visible_pct median_visible_row scans_with_3_adjacent')
    for h in (10, 12.5, 15):
        for pitch in (0, 5, 10, 18.15):
            projection = ScanProjection(estimate(h, pitch))
            pixels, visible = projection.project_xy(xy)
            mask = np.zeros(len(xy), dtype=bool)
            mask[visible] = True
            hits = 0
            for points, ids, keep in zip(selected, beam_ids, np.split(mask, cuts)):
                edges = ((np.diff(ids[keep]) == 1) &
                         (np.linalg.norm(np.diff(points[keep], axis=0), axis=1) <= .20))
                hits += int(np.any(edges[1:] & edges[:-1]))
            row = np.median(pixels[:, 1]) if len(pixels) else '-'
            print(h, pitch, round(100*len(pixels)/len(xy), 2), row, hits)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, help='ROS 2 zstd FILE bag directory')
    args = parser.parse_args()
    # One synthetic 0.4 m strip at the nominal 0.725 m camera-to-car distance.
    angles = np.linspace(-np.arctan(.2), np.arctan(.2), 101)
    sample = SimpleNamespace(ranges=1/np.cos(angles), angle_min=np.pi/2+angles[0],
                             angle_increment=angles[1]-angles[0], range_min=.1, range_max=15.)
    sweep(recorded_scans(args.bag) if args.bag else [sample])
