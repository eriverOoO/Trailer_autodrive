"""Run the real detectors / geometry models on extracted frames and log cost.

  yolo   existing ride-on YOLO11n ONNX (same class, confidence as the field GUI)
  moge   official MoGe-2 checkpoint (microsoft/MoGe, v2 model) on the raw RGB frame

Outputs per bag directory:
  yolo.json                          boxes per frame + per-frame latency
  moge_<tag>/points.npy              float16 (N, H/2, W/2, 3) camera-frame point map, metres
  moge_<tag>/mask.npy                bool    (N, H/2, W/2) model validity mask
  moge_<tag>/meta.json               intrinsics, latency, memory, checkpoint hash
The point maps are model output exactly as returned (metric scale as predicted);
no LiDAR or ground truth enters here.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import time

import cv2
import numpy as np
import psutil


def frames(directory):
    return sorted((Path(directory) / 'frames').glob('*.png'))


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def run_yolo(directory, model, confidence, provider):
    from camera_perception_pkg.ride_on_detector import RideOnOnnxDetector
    detector = RideOnOnnxDetector(str(model), confidence=confidence)
    if provider != 'CPUExecutionProvider':
        import onnxruntime as ort
        detector.session = ort.InferenceSession(str(model), providers=[provider, 'CPUExecutionProvider'])
    detector.detect(np.zeros((480, 640, 3), np.uint8))
    out, times = [], []
    for f in frames(directory):
        image = cv2.imread(str(f))  # BGR, the same channel order the field node passes
        start = time.perf_counter()
        candidates = detector.detect(image)
        times.append((time.perf_counter() - start) * 1000)
        out.append([dict(box=list(map(int, cv2.boundingRect(c.contour))), confidence=c.confidence)
                    for c in candidates])
    meta = dict(model=str(model), sha256=sha256(model), confidence=confidence, provider=provider,
                latency_ms=dict(mean=float(np.mean(times)), p50=float(np.median(times)),
                                p95=float(np.quantile(times, .95))),
                rss_mib=psutil.Process().memory_info().rss / 2**20,
                frames_with_detection=int(sum(bool(d) for d in out)), frames=len(out))
    (Path(directory) / 'yolo.json').write_text(json.dumps(dict(meta=meta, detections=out, latency_ms=times)))
    print(json.dumps(meta))


def run_moge(directory, checkpoint, tag, fov_x, tokens, image_bgr_is_rgb=False):
    import torch
    from moge.model.v2 import MoGeModel
    out = Path(directory) / f'moge_{tag}'
    out.mkdir(exist_ok=True)
    device = torch.device('cuda')
    model = MoGeModel.from_pretrained(str(checkpoint)).to(device).eval()
    files = frames(directory)
    first = cv2.imread(str(files[0]))
    h, w = first.shape[:2]
    points = np.lib.format.open_memmap(out / 'points.npy', 'w+', np.float16, (len(files), h // 2, w // 2, 3))
    masks = np.zeros((len(files), h // 2, w // 2), bool)
    intr, times = [], []
    torch.cuda.reset_peak_memory_stats()
    process = psutil.Process()
    with torch.inference_mode():
        for _ in range(3):  # warm-up, excluded from timing
            model.infer(torch.zeros(3, h, w, device=device), num_tokens=tokens, use_fp16=True, fov_x=fov_x)
        for i, f in enumerate(files):
            bgr = cv2.imread(str(f))
            rgb = bgr if image_bgr_is_rgb else cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            torch.cuda.synchronize()
            start = time.perf_counter()
            image = torch.from_numpy(rgb).to(device).permute(2, 0, 1).float() / 255.
            o = model.infer(image, num_tokens=tokens, use_fp16=True, fov_x=fov_x)
            p = o['points'].float()
            torch.cuda.synchronize()
            times.append((time.perf_counter() - start) * 1000)
            p = torch.nn.functional.interpolate(p.permute(2, 0, 1)[None], (h // 2, w // 2), mode='nearest')[0]
            m = torch.nn.functional.interpolate(o['mask'][None, None].float(), (h // 2, w // 2), mode='nearest')[0, 0] > .5
            points[i] = p.permute(1, 2, 0).cpu().numpy().astype(np.float16)
            masks[i] = m.cpu().numpy()
            intr.append(o['intrinsics'].float().cpu().numpy())
    points.flush()
    np.save(out / 'mask.npy', masks)
    intr = np.asarray(intr)
    fx_norm = intr[:, 0, 0]  # MoGe intrinsics are normalised by image width/height
    fov_est = np.degrees(2 * np.arctan(0.5 / fx_norm))
    meta = dict(checkpoint=str(checkpoint), sha256=sha256(checkpoint), torch=torch.__version__,
                gpu=torch.cuda.get_device_name(), num_tokens=tokens, fp16=True, fov_x_given=fov_x,
                fov_x_estimated_deg=dict(median=float(np.median(fov_est)), p05=float(np.quantile(fov_est, .05)),
                                         p95=float(np.quantile(fov_est, .95))),
                intrinsics_normalised=intr.tolist(), image_size=[w, h], stored_size=[w // 2, h // 2],
                latency_ms=dict(mean=float(np.mean(times)), p50=float(np.median(times)),
                                p95=float(np.quantile(times, .95)), max=float(np.max(times))),
                latency_ms_per_frame=times,
                gpu_peak_allocated_mib=torch.cuda.max_memory_allocated() / 2**20,
                gpu_peak_reserved_mib=torch.cuda.max_memory_reserved() / 2**20,
                rss_mib=process.memory_info().rss / 2**20, frames=len(files),
                gpu_shared_note='GPU was shared with other users\' training jobs during this run; '
                                'latency is an upper bound for a dedicated GPU.')
    (out / 'meta.json').write_text(json.dumps(meta))
    print(json.dumps({k: v for k, v in meta.items() if k not in ('intrinsics_normalised', 'latency_ms_per_frame')}))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    y = sub.add_parser('yolo')
    y.add_argument('directory', type=Path)
    y.add_argument('--model', type=Path, required=True)
    y.add_argument('--confidence', type=float, default=.65)
    y.add_argument('--provider', default='CPUExecutionProvider')
    m = sub.add_parser('moge')
    m.add_argument('directory', type=Path)
    m.add_argument('--checkpoint', type=Path, default=Path(os.environ.get('MOGE_CHECKPOINT', '')))
    m.add_argument('--tag', default='vits')
    m.add_argument('--fov-x', type=float, help='horizontal FOV in degrees; omit to let MoGe estimate it')
    m.add_argument('--tokens', type=int, default=1200)
    a = p.parse_args()
    if a.cmd == 'yolo':
        run_yolo(a.directory, a.model, a.confidence, a.provider)
    else:
        run_moge(a.directory, a.checkpoint, a.tag, a.fov_x, a.tokens)
