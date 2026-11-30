"""Rendering entry point.

Everything that renders goes through a `RenderFn` with gsplat.rasterization's keyword
signature, defaulting to gsplat itself. Tests inject a small differentiable stand-in
because gsplat needs CUDA (its PyTorch reference path still calls CUDA kernels).
"""

from __future__ import annotations

from typing import Any, Callable, Dict, Tuple

RenderFn = Callable[..., Tuple[Any, Any, Dict[str, Any]]]


def gsplat_render(**kwargs):
    from gsplat import rasterization  # imported lazily: needs CUDA at call time

    return rasterization(**kwargs)
