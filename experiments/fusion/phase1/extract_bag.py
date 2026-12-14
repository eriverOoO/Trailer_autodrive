"""Extract time-matched camera frames, G6 scans and Cartographer poses from a field MCAP bag.

Reads the original zstd-compressed MCAP files in a streaming way and never writes next to
them. Output (one directory per bag):
  frames/NNNNN.png         raw C920 frame (BGR as recorded, written losslessly)
  frames.npz               per-frame: image stamp, matched scan ranges, scan stamp offset,
                           map->laser pose at the image stamp, pose availability flag
  map.npz                  last /map OccupancyGrid received (Cartographer output)
  extract.json             provenance: source files, counts, sampling, sync statistics
"""
from pathlib import Path
import argparse
import bisect
import json
import math

import cv2
import numpy as np
import zstandard
from mcap.reader import NonSeekingReader
from mcap_ros2.decoder import DecoderFactory

IMAGE = '/parking_vision/image_raw'
TOPICS = [IMAGE, '/scan', '/tf', '/map']


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """SE(2) composition a*b, poses are (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


class Track:
    """Time-indexed SE(2) transform samples with linear interpolation."""

    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def finish(self):
        order = np.argsort(self.t)
        self.t = list(np.asarray(self.t)[order])
        self.v = [self.v[i] for i in order]

    def at(self, t, max_gap):
        i = bisect.bisect_left(self.t, t)
        if not self.t:
            return None
        if i == 0 or i == len(self.t):
            j = 0 if i == 0 else len(self.t) - 1
            return self.v[j] if abs(self.t[j] - t) <= max_gap else None
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > max_gap:
            return None
        w = (t - t0) / max(t1 - t0, 1e-9)
        a, b = self.v[i - 1], self.v[i]
        dyaw = (b[2] - a[2] + math.pi) % (2 * math.pi) - math.pi
        return (a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), a[2] + w * dyaw)


def messages(bag_dir):
    for part in sorted(Path(bag_dir).glob('*.mcap.zstd')):
        with open(part, 'rb') as raw:
            stream = zstandard.ZstdDecompressor().stream_reader(raw)
            reader = NonSeekingReader(stream, decoder_factories=[DecoderFactory()])
            yield from reader.iter_decoded_messages(topics=TOPICS)


def extract(bag_dir, output, rate_hz, max_sync_s):
    output = Path(output)
    (output / 'frames').mkdir(parents=True, exist_ok=True)
    map_odom, odom_laser = Track(), Track()
    scans_t, scans = [], []
    images = []  # (stamp, receive_time, image)
    last_map, counts = None, {t: 0 for t in TOPICS}
    next_image = -math.inf
    meta = None
    for _, channel, message, decoded in messages(bag_dir):
        counts[channel.topic] += 1
        if channel.topic == '/tf':
            for tr in decoded.transforms:
                q, p = tr.transform.rotation, tr.transform.translation
                value = (p.x, p.y, yaw_of(q))
                key = (tr.header.frame_id, tr.child_frame_id)
                if key == ('map', 'odom'):
                    map_odom.add(stamp(tr.header), value)
                elif key == ('odom', 'laser_frame'):
                    odom_laser.add(stamp(tr.header), value)
        elif channel.topic == '/scan':
            scans_t.append(stamp(decoded.header))
            scans.append(np.asarray(decoded.ranges, np.float32))
            if meta is None:
                meta = dict(angle_min=decoded.angle_min, angle_increment=decoded.angle_increment,
                            range_min=decoded.range_min, range_max=decoded.range_max,
                            frame_id=decoded.header.frame_id)
        elif channel.topic == '/map':
            last_map = decoded
        elif channel.topic == IMAGE:
            t = stamp(decoded.header)
            if t < next_image:
                continue
            next_image = t + 1.0 / rate_hz
            frame = np.frombuffer(decoded.data, np.uint8).reshape(decoded.height, decoded.width, 3)
            images.append((t, message.log_time * 1e-9, frame.copy(), decoded.encoding))
    map_odom.finish()
    odom_laser.finish()
    order = np.argsort(scans_t)
    scans_t = np.asarray(scans_t)[order]
    scans = [scans[i] for i in order]
    beams = {len(s) for s in scans}

    rows = dict(image_stamp=[], scan_offset_s=[], pose=[], pose_ok=[], scan=[], index=[])
    width = max(beams)
    for k, (t, _, frame, _) in enumerate(images):
        j = int(np.argmin(abs(scans_t - t)))
        offset = float(scans_t[j] - t)
        a, b = map_odom.at(t, 1.5), odom_laser.at(t, .3)
        pose = compose(a, b) if (a is not None and b is not None) else (np.nan,) * 3
        scan = np.full(width, np.nan, np.float32)
        # G6 beam count varies slightly per revolution; resample onto a fixed grid by angle.
        src = scans[j]
        angle = meta['angle_min'] + meta['angle_increment'] * np.arange(len(src))
        grid = -math.pi + 2 * math.pi * np.arange(width) / width
        idx = np.clip(np.round((grid - angle[0]) / meta['angle_increment']).astype(int), 0, len(src) - 1)
        scan[:] = src[idx]
        cv2.imwrite(str(output / 'frames' / f'{k:05d}.png'), frame)
        rows['image_stamp'].append(t)
        rows['scan_offset_s'].append(offset)
        rows['pose'].append(pose)
        rows['pose_ok'].append(a is not None and b is not None)
        rows['scan'].append(scan)
        rows['index'].append(k)
    np.savez_compressed(output / 'frames.npz', **{k: np.asarray(v) for k, v in rows.items()},
                        scan_angles=-math.pi + 2 * math.pi * np.arange(width) / width,
                        range_min=meta['range_min'], range_max=meta['range_max'])
    if last_map is not None:
        info = last_map.info
        np.savez_compressed(output / 'map.npz',
                            data=np.asarray(last_map.data, np.int8).reshape(info.height, info.width),
                            resolution=info.resolution,
                            origin=(info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)),
                            stamp=stamp(last_map.header))
    offsets = np.abs(rows['scan_offset_s'])
    report = dict(bag=str(Path(bag_dir).resolve()), parts=[p.name for p in sorted(Path(bag_dir).glob('*.mcap.zstd'))],
                  counts=counts, sampled_frames=len(images), sample_rate_hz=rate_hz,
                  image_encoding=images[0][3] if images else None, scan_beam_counts=sorted(beams),
                  scan_frame=meta['frame_id'] if meta else None,
                  sync_abs_offset_s=dict(median=float(np.median(offsets)), p95=float(np.quantile(offsets, .95)),
                                         max=float(offsets.max())),
                  frames_over_sync_limit=int((offsets > max_sync_s).sum()), sync_limit_s=max_sync_s,
                  pose_available=int(np.sum(rows['pose_ok'])),
                  image_transport_latency_s=float(np.median([r - t for t, r, _, _ in images])),
                  note='scan stamp = G6 driver header stamp; image stamp = camera node header stamp. '
                       'Both are host clock; no hardware trigger exists.')
    (output / 'extract.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('bag_dir', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--rate', type=float, default=2.0, help='image sampling rate in Hz')
    p.add_argument('--max-sync', type=float, default=0.05, help='flag frames whose nearest scan is further than this')
    a = p.parse_args()
    extract(a.bag_dir, a.output, a.rate, a.max_sync)
