"""Arm C: run the OFFICIAL PointDiT wild-image command on extracted frames.

No substitute model is ever used. If the gated DINOv3 encoder weights are absent this script
records status 'unverified' and exits with code 2; downstream evaluation then reports arm C as
unverified rather than inventing numbers.

PointDiT predicts an affine-invariant point map (normalised space, not metres). Evaluation
therefore always applies the LiDAR-anchored scale/shift fit (geometry.anchor_fit) to C.

Usage (after placing dinov3_vitl16_pretrain_lvd1689m-8aa4cbdd.pth in $DINOV3_WEIGHTS_DIR and
pointditl-512-mixdata-nodinov3-240c1a4f.pth in $POINTDIT_REPO/pretrained):
    python phase1/pointdit_infer.py runs/phase1/data/184243 --size l
Output layout matches MoGe: pointdit_<size>/points.npy (N, H/2, W/2, 3) float16, meta.json.
"""
from pathlib import Path
import argparse
import json
import os
import subprocess
import sys
import time

import cv2
import numpy as np

MODELS = {
    'b': ('PointDiT-B/16', 'dinov3_vitb16', 'pointditb-512-mixdata-nodinov3-1d42aacf.pth',
          'dinov3_vitb16_pretrain_lvd1689m-73cec8be.pth'),
    'l': ('PointDiT-L/16', 'dinov3_vitl16', 'pointditl-512-mixdata-nodinov3-240c1a4f.pth',
          'dinov3_vitl16_pretrain_lvd1689m-8aa4cbdd.pth'),
}


def main(directory, size, python, steps):
    repo = Path(os.environ['POINTDIT_REPO'])
    dino_dir = Path(os.environ['DINOV3_WEIGHTS_DIR'])
    arch, feature, ckpt, dino = MODELS[size]
    out = Path(directory) / f'pointdit_{size}'
    out.mkdir(exist_ok=True)
    missing = [str(p) for p in (repo / 'pretrained' / ckpt, dino_dir / dino, repo / 'third_party' / 'dinov3')
               if not p.exists()]
    if missing:
        status = dict(status='unverified', reason='official PointDiT inputs missing (DINOv3 weights are gated)',
                      missing=missing, checked_at=time.strftime('%Y-%m-%dT%H:%M:%S%z'))
        (out / 'meta.json').write_text(json.dumps(status, indent=2))
        print(json.dumps(status, indent=2))
        sys.exit(2)
    frames = Path(directory).resolve() / 'frames'
    save = out / 'raw'
    cmd = [python, 'main.py', '--model', arch, '--feature_embedding_type', feature, '--proj_dropout', '0.0',
           '--evaluate_gen', '--eval_wild_images', '--eval_wild_images_dir', str(frames),
           '--eval_wild_images_name', 'frames', '--img_size', '512', '--num_sampling_steps', str(steps),
           '--pretrained', f'pretrained/{ckpt}', '--save_raw_depth_npy', '--output_dir', str(save)]
    env = dict(os.environ, DINOV3_WEIGHTS_DIR=str(dino_dir))
    start = time.perf_counter()
    subprocess.run(cmd, cwd=repo, env=env, check=True)
    wall = time.perf_counter() - start
    files = sorted(frames.glob('*.png'))
    h, w = cv2.imread(str(files[0])).shape[:2]
    points = np.full((len(files), h // 2, w // 2, 3), np.nan, np.float16)
    for i, f in enumerate(files):
        found = list(save.rglob(f'{f.stem}_pointcloud_pred.npy'))
        if not found:
            continue
        p = np.load(found[0]).astype(np.float32)
        if p.ndim == 3 and p.shape[0] == 3:
            p = p.transpose(1, 2, 0)
        points[i] = cv2.resize(p, (w // 2, h // 2), interpolation=cv2.INTER_NEAREST)
    np.save(out / 'points.npy', points)
    (out / 'meta.json').write_text(json.dumps(dict(
        status='executed', command=cmd, checkpoint=ckpt, dinov3=dino, sampling_steps=steps,
        wall_time_s=wall, frames=len(files), mean_latency_ms_incl_io=wall * 1000 / len(files),
        note='Affine-invariant output; metric scale only via LiDAR anchoring.'), indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('directory', type=Path)
    p.add_argument('--size', choices=MODELS, default='l')
    p.add_argument('--python', default=sys.executable)
    p.add_argument('--steps', type=int, default=3, help='diffusion steps (official demo uses 3)')
    a = p.parse_args()
    main(a.directory, a.size, a.python, a.steps)
