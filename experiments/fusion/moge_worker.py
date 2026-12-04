"""Persistent MoGe-2 worker for new rendered frames in a closed-loop run."""
from pathlib import Path
import argparse
import contextlib
import sys
import numpy as np
import torch
from moge.model.v2 import MoGeModel


def run(checkpoint, tokens):
    with contextlib.redirect_stdout(sys.stderr):
        model = MoGeModel.from_pretrained(checkpoint).to('cuda').eval()
    for line in sys.stdin:
        folder = Path(line.strip())
        with contextlib.redirect_stdout(sys.stderr):
            image = torch.from_numpy(np.load(folder/'rgb.npy')).to('cuda', dtype=torch.float32)
            inferred = model.infer(image.permute(2, 0, 1)/255., num_tokens=tokens, fov_x=65.,
                                   use_fp16=True)
            np.save(folder/'points.npy', inferred['points'].float().cpu().numpy())
        print('ok', flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('checkpoint', type=Path)
    p.add_argument('--tokens', type=int, default=600)
    a = p.parse_args()
    run(a.checkpoint, a.tokens)
