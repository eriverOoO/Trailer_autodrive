"""Verify affine calibration mechanics with known affine transform, not inference."""
from pathlib import Path
import argparse
import json
import numpy as np

from perception import affine_fit, calibration, projection, scan_message
from scene import BEAMS, CAMERA, H, LIDAR, OPT_TO_BODY, W


def check(sensor_dir):
    rng = np.random.default_rng(710)
    points = rng.uniform(-1., 2., (100, 3))
    scale, shift = 2.4, np.array([.25, -.43, 2.1])
    clean = scale*points+shift
    observations = clean+rng.normal(0, .005, clean.shape)
    observations[10:24] += rng.uniform(1., 2., (14, 3))
    s, t, residual, n = affine_fit(points, observations)
    assert abs(s-scale) < .01 and np.linalg.norm(t-shift) < .02
    try:
        affine_fit(np.ones((50, 3)), np.ones((50, 3)))
    except ValueError:
        degenerate = 'rejected'
    else:
        raise AssertionError('Accepted a degenerate fit')

    success, guarded = 0, 0
    for file in sorted(sensor_dir.glob('*.npz')):
        with np.load(file) as data:
            scans = data['scans'][:, 0]
        for scan in scans:
            pixels, _, ids = projection(LIDAR[2]).projected_returns(scan_message(scan), return_indices=True)
            test = np.full((H, W, 3), np.nan)
            order = np.argsort(scan[ids])[::-1]
            for (u, v), i in zip(pixels[order], ids[order]):
                xyz = (LIDAR + scan[i]*BEAMS[i] - CAMERA) @ OPT_TO_BODY
                test[v, u] = (xyz-shift)/scale
            try:
                actual_s, actual_t, _, _ = calibration(scan, test)
            except ValueError:
                guarded += 1
                continue
            assert abs(actual_s-scale)<.025 and np.linalg.norm(actual_t-shift)<.05
            success += 1
    assert success > 0 and guarded > 0
    return dict(seed=710, expected_scale=scale, fitted_scale=s, expected_shift_m=shift.tolist(),
                fitted_shift_m=t.tolist(), holdout_p80_m=residual, inliers=n, degenerate=degenerate,
                exact_affine_projected_frames_fit=success, exact_affine_projected_frames_rejected=guarded,
                note='Calibration mechanics only. Input XYZ constructed from known affine transform of beam geometry; no model inference or measured accuracy claim.')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('sensors', type=Path)
    p.add_argument('output', type=Path)
    a = p.parse_args()
    result = check(a.sensors)
    rendered = json.dumps(result, indent=2)
    a.output.write_text(rendered+'\n')
    print(rendered)
