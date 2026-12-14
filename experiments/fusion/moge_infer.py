"""Run official MoGe v2 against the exact RGB in sensor records."""
from pathlib import Path
import argparse
import hashlib
import json
import time
import numpy as np
import torch
from moge.model.v2 import MoGeModel


def run(sensor_dir, output, checkpoint, device, tokens, seed, fov):
    output.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(seed)
    torch.set_num_threads(4)
    gpu = device.startswith('cuda')
    model = MoGeModel.from_pretrained(checkpoint).to(device).eval()
    peak = 0
    for file in sorted(sensor_dir.glob('*.npz')):
        with np.load(file) as recording:
            images = recording['rgb']
        points, elapsed = [], []
        for rgb in images:
            if gpu:
                torch.cuda.synchronize()
                torch.cuda.reset_peak_memory_stats()
            start = time.perf_counter()
            image = torch.from_numpy(rgb).to(device, dtype=torch.float32).permute(2, 0, 1)/255.
            output_maps = model.infer(image, num_tokens=tokens, use_fp16=gpu, fov_x=fov)
            point_map = output_maps['points'].float().cpu().numpy()
            if gpu:
                torch.cuda.synchronize()
                peak = max(peak, torch.cuda.max_memory_allocated())
            elapsed.append((time.perf_counter()-start)*1000)
            points.append(point_map)
            del output_maps
        np.savez_compressed(output/file.name, points=np.array(points), elapsed_ms=elapsed,
                            gpu_peak_bytes=peak)
        print(file.stem, 'frames', len(points), 'mean_ms', round(np.mean(elapsed), 2), flush=True)
    (output/'model.json').write_text(json.dumps({
        'torch': torch.__version__, 'device': device, 'tokens': tokens, 'seed': seed,
        'fov_x': fov, 'checkpoint_sha256': hashlib.file_digest(
            open(checkpoint, 'rb'), 'sha256').hexdigest() if hasattr(hashlib, 'file_digest')
        else hashlib.sha256(Path(checkpoint).read_bytes()).hexdigest(),
        'gpu': torch.cuda.get_device_name() if gpu else None,
        'gpu_peak_allocated_bytes': peak,
    }, indent=2))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('sensor_dir', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('checkpoint', type=Path)
    p.add_argument('--device', default='cuda')
    p.add_argument('--tokens', type=int, default=600)
    p.add_argument('--seed', type=int, default=710)
    p.add_argument('--fov', type=float, help='Known sensor FOV. Leave unset for uncalibrated recordings.')
    a = p.parse_args()
    run(a.sensor_dir, a.output, a.checkpoint, a.device, a.tokens, a.seed, a.fov)
