"""Read a field MCAP snapshot; select RGB and adjacent scan without metric labels."""
import argparse
from pathlib import Path
import shutil
import tempfile

import numpy as np
import rclpy.serialization
import rosbag2_py
from sensor_msgs.msg import Image, LaserScan

TOPICS = ('/parking_vision/image_raw', '/scan')


def stamp(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def image_rgb(msg):
    order = {'rgb8': slice(None), 'bgr8': slice(None, None, -1), '8UC3': slice(None, None, -1)}
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    return raw[:, :msg.width*3].reshape(msg.height, msg.width, 3)[..., order[msg.encoding]].copy()


def extract(source, output, count, stride):
    output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output) as work:
        staging = Path(work)
        shutil.copyfile(source/'metadata.yaml', staging/'metadata.yaml')
        for stream in source.glob('*.mcap.zstd'):
            (staging/stream.name).symlink_to(stream.resolve())
        reader = rosbag2_py.SequentialCompressionReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(staging), storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
        captures, last_scan, last_time = [], None, 0
        while reader.has_next() and len(captures) < count:
            topic, raw, time = reader.read_next()
            if topic == '/scan':
                last_scan = rclpy.serialization.deserialize_message(raw, LaserScan)
            elif last_scan is not None and time-last_time >= stride*10**9:
                msg = rclpy.serialization.deserialize_message(raw, Image)
                captures.append((image_rgb(msg), np.asarray(last_scan.ranges), stamp(msg), stamp(last_scan),
                                 last_scan.angle_min, last_scan.angle_increment))
                last_time = time
        del reader
    if not captures:
        raise RuntimeError('No usable RGB/scan pairs in recording')
    rgb, scans, rgb_time, scan_time, amin, astep = zip(*captures)
    counts = np.array([len(scan) for scan in scans])
    padded = np.full((len(scans), counts.max()), np.nan, dtype=np.float32)
    for i, scan in enumerate(scans):
        padded[i, :counts[i]] = scan
    np.savez_compressed(output/'field_184243.npz', rgb=np.array(rgb), scans=padded,
                        scan_count=counts, rgb_stamp_ns=rgb_time, scan_stamp_ns=scan_time, angle_min=amin,
                        angle_increment=astep)
    print(f'Saved {len(captures)} RGB/scan pairs from {source}')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--count', type=int, default=12)
    p.add_argument('--stride', type=float, default=16.)
    a = p.parse_args()
    extract(a.source, a.output, a.count, a.stride)
