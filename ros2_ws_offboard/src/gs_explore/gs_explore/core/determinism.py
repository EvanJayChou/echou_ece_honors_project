"""Seeding and deterministic flags (design §6.3).

Bit-exact reruns are not expected: CUDA splatting accumulates gradients with atomics.
Seeds make data order and initialization reproducible; the residual noise is measured
(same run, same seed, twice) and reported, not assumed away.
"""

from __future__ import annotations

import os
import random

import numpy as np


def configure_cuda_env() -> None:
    """Must run before CUDA is initialized (call at CLI start)."""
    os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG', ':4096:8')


def seed_everything(seed: int, deterministic: bool = True):
    """Seed Python, NumPy and torch; return a torch.Generator for data order."""
    import torch

    random.seed(seed)
    np.random.seed(seed % (2 ** 32))
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    if deterministic:
        torch.use_deterministic_algorithms(True, warn_only=True)
        torch.backends.cudnn.benchmark = False
        torch.backends.cudnn.deterministic = True
    gen = torch.Generator()
    gen.manual_seed(seed)
    return gen
