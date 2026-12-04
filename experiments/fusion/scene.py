"""Headless deterministic kinematic sensor rig and 3D ray-cast scenes."""
from pathlib import Path
import argparse
from dataclasses import dataclass
import json
import math
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'mvsim_slam_real/src/mvsim_slam_real_bringup/config'
GEOMETRY = yaml.safe_load((CONFIG / 'vehicle_geometry.yaml').read_text())
MOUNT = yaml.safe_load((CONFIG / 'camera_lidar_mount_estimate.yaml').read_text())['left_mount_estimate']
SCENARIOS = ('tall', 'low_car', 'cones', 'corridor', 'lobby', 'reflective', 'lighting', 'occlusion')
ANGLE = np.linspace(-np.pi, np.pi, 720, endpoint=False)
FOV = 65.
H, W = 192, 256
F = (W / 2) / math.tan(math.radians(FOV / 2))
K = np.array([[F, 0, (W - 1) / 2], [0, F, (H - 1) / 2], [0, 0, 1.]])
V, U = np.indices((H, W))
RAYS = np.stack(((U - K[0, 2]) / F, (V - K[1, 2]) / F, np.ones_like(U)), axis=-1)
# Extrinsic convention: world x forward, y left, z up. Optical x right, y down, z forward.
OPT_TO_BODY = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])
LIDAR = np.array(GEOMETRY['lidar_mounting_offset'][:3])
LIDAR[0] -= GEOMETRY['tractor_rear_axle_position'][0]
CAMERA = np.array([LIDAR[0] + MOUNT['forward_m'], MOUNT['left_m'], .55])
PITCH = GEOMETRY['lidar_mounting_offset'][4]
LASER_ROT = np.array([[np.cos(PITCH), 0, np.sin(PITCH)], [0, 1, 0],
                      [-np.sin(PITCH), 0, np.cos(PITCH)]])
BEAMS = np.c_[np.cos(ANGLE), np.sin(ANGLE), np.zeros(len(ANGLE))] @ LASER_ROT.T
ORIGIN = np.array([-2.5, -4.])
RES = .05
SHAPE = (160, 290)


@dataclass(frozen=True)
class Object:
    lo: tuple
    hi: tuple
    rgb: tuple
    label: int
    reflective: bool = False


def world(name, rng):
    x = 1.45 + rng.uniform(-.12, .12)
    gap = 3.6 + rng.uniform(-.12, .12)
    y = 1.00 + rng.uniform(-.08, .08)
    length, width = GEOMETRY['tractor_length'], GEOMETRY['tractor_width']
    objects = []
    for label, x0, rgb in [(1, x, (174, 35, 31)), (2, x + length + gap, (52, 119, 180))]:
        top = .94 if name in ('tall', 'corridor', 'lobby', 'reflective', 'cones') else .55
        reflective = name == 'reflective' and label == 2
        if top > .9:
            objects.append(Object((x0, y, 0), (x0+length, y+width, top), rgb, label, reflective))
        else:
            objects += [
                Object((x0, y, .13), (x0+length, y+width, .38), rgb, label),
                Object((x0+.25, y+.07, .38), (x0+.67, y+width-.07, top), (46, 51, 58), label),
            ]
            for ax in (.19, .74):
                for side in (0., width-.09):
                    objects.append(Object((x0+ax-.10, y+side, 0),
                                          (x0+ax+.10, y+side+.09, .24), (38, 38, 39), label))
    if name == 'cones':
        for i in range(5):
            r = .10 * (1 - i / 5)
            objects.append(Object((x + length + gap*.46-r, y+.23-r, i*.072),
                                  (x + length + gap*.46+r, y+.23+r, (i+1)*.072),
                                  (238, 104, 23) if i != 2 else (238, 237, 228), 3))
    if name == 'occlusion':
        objects.append(Object((x+length+gap-.6, y-.45, 0),
                              (x+length+gap-.27, y-.31, 1.15), (98, 97, 86), 3))
    if name != 'lobby':
        objects.append(Object((-9, y+1.22, 0), (24, y+1.38, 3), (169, 174, 182), 0))
    if name == 'corridor':
        objects.append(Object((-9, -1.9, 0), (24, -1.75, 3), (168, 166, 158), 0))
    return objects, (x+length, x+length+gap, y, y+1.10)


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def rays(objects, center, directions, limit):
    """One point per ray; parameter is optical z for RGB and range for G6."""
    safe = np.where(abs(directions) > 1e-9, directions, 1e-9)
    depth = np.full(directions.shape[:-1], limit)
    indices = np.full(depth.shape, -1, np.int16)
    face = np.zeros(depth.shape, np.int8)
    for i, obj in enumerate(objects):
        a, b = (np.asarray(obj.lo)-center)/safe, (np.asarray(obj.hi)-center)/safe
        near = np.minimum(a, b)
        enter = near.max(axis=-1)
        leave = np.maximum(a, b).min(axis=-1)
        hit = (enter > .04) & (leave >= enter) & (enter < depth)
        depth[hit] = enter[hit]
        indices[hit] = i
        face[hit] = near[hit].argmax(axis=-1)
    return depth, indices, face


def observe(objects, state, light, random_seed):
    rng = np.random.default_rng(random_seed)
    rot = rotation(state[2])
    pos = np.r_[state[:2], 0.]
    cam_center = CAMERA @ rot.T + pos
    directions = RAYS @ (rot @ OPT_TO_BODY).T
    floor = Object((-50, -50, -.1), (50, 50, 0), (112, 110, 106), 0)
    scene = [floor, *objects]
    depth, ids, face = rays(scene, cam_center, directions, 20.)
    xyz = cam_center + directions * depth[..., None]
    img = np.broadcast_to(np.array([185., 198., 212.]), xyz.shape).copy()
    truth_ids = np.zeros(ids.shape, dtype=np.int16)
    for j, obj in enumerate(scene):
        m = ids == j
        modulation = (np.array([.84, .92, 1.])[face[m]]
                      * (1 + .05*np.sin(xyz[m, 0]*37)*np.sin(xyz[m, 1]*33+xyz[m, 2]*31)))
        img[m] = np.array(obj.rgb) * modulation[:, None]
        truth_ids[m] = obj.label
        if obj.reflective:
            img[m] = .42*img[m] + .58*img[m][::-1, ::-1]
    stripes = (ids == 0) & (abs(xyz[..., 1]-.87) < .021)
    img[stripes] = (226, 225, 211)
    image_noise = rng.normal(0, .9, img.shape)
    rgb = np.clip(img*light + image_noise, 0, 255).astype(np.uint8)

    scan = []
    # Identical beam noise draws at both mount heights; geometry changed only in E.
    noise, drops = rng.normal(0., .007, len(ANGLE)), rng.random(len(ANGLE))
    for height in (LIDAR[2], .30):
        center = np.r_[LIDAR[:2], height] @ rot.T + pos
        ranges, hits, _ = rays(objects, center, BEAMS @ rot.T, 8.)
        reflective = np.array([o.reflective for o in objects])[hits.clip(min=0)]
        ranges = np.where((hits >= 0) & ~(reflective & (drops < .70)),
                          ranges+noise, np.inf)
        scan.append(ranges.astype(np.float32))
    depth[ids < 0] = np.nan
    return rgb, np.array(scan), depth.astype(np.float32), truth_ids


def generate(output, scenarios, seeds, frames):
    sensors, evaluation = output/'sensors', output/'truth'
    sensors.mkdir(parents=True, exist_ok=True)
    evaluation.mkdir(parents=True, exist_ok=True)
    for name in scenarios:
        for seed in seeds:
            rng = np.random.default_rng(seed)
            objects, bay = world(name, rng)
            x = np.linspace(0., 8.35, frames)
            dt = (x[1]-x[0])/GEOMETRY['forward_velocity']
            states = np.c_[x, np.zeros((frames, 3))]
            odo = np.r_[0., np.diff(x)*(1+rng.normal(.008, .006, frames-1))]
            gyro = rng.normal(0., .00065, (frames, 2))
            values = [observe(objects, q, (.26+.65*((i % 3)/2) if name == 'lighting' else 1.),
                              seed*10000+i) for i, q in enumerate(states)]
            rgb, scan, depth, ids = map(np.array, zip(*values))
            key = f'{name}_{seed}'
            np.savez_compressed(sensors/f'{key}.npz', rgb=rgb, scans=scan, odo=odo, gyro=gyro,
                                dt=dt, initial=np.zeros(4), intrinsics=K)
            boxes = np.array([(*o.lo, *o.hi, o.label) for o in objects])
            np.savez_compressed(evaluation/f'{key}.npz', pose=states, depth=depth, ids=ids,
                                boxes=boxes, bay=bay)
    (output/'sensor_config.json').write_text(json.dumps({
        'camera_xyz_from_rear_axle_m': CAMERA.tolist(), 'camera_extrinsics': 'simulation assumption',
        'horizontal_fov_deg': FOV, 'intrinsics': K.tolist(), 'lidar_xyz_m': LIDAR.tolist(),
        'lidar_e_height_m': .30, 'scan_beams': len(ANGLE), 'scan_range_max_m': 8,
        'pitch_rad': PITCH, 'scenarios': scenarios, 'seeds': seeds, 'frames': frames}, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('--scenarios', nargs='+', choices=SCENARIOS, default=SCENARIOS)
    p.add_argument('--seeds', nargs='+', type=int, default=[101, 202, 303])
    p.add_argument('--frames', type=int, default=9)
    args = p.parse_args()
    if args.frames < 3:
        p.error('at least three frames required')
    generate(args.output, args.scenarios, args.seeds, args.frames)
