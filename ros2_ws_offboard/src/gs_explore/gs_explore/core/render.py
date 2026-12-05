"""Rendering entry point.

Everything that renders goes through a `RenderFn` with gsplat.rasterization's keyword
signature and return value (colors, alphas, info), defaulting to gsplat itself. Tests
inject a small differentiable stand-in because gsplat needs CUDA (its PyTorch reference
path still calls CUDA kernels).

Which rasterizer a splat needs is part of the model, not of the caller: `ModelSpec`
(model.type 3dgs | 2dgs, model.rasterize_mode classic | antialiased) is written as
model.json next to every PLY that `train` / `retrain` / `eval-splat` write, and
`model_render_fn` turns a spec into a RenderFn. A PLY without model.json (live maps,
splatfacto, older splats) is 3dgs / classic.

For 2DGS, `model_render_fn` wraps gsplat.rasterization_2dgs, whose 7-tuple return is
folded into the usual triple: the extra outputs go into info under '2dgs_normals',
'2dgs_normals_from_depth', '2dgs_distort' and '2dgs_median'. Callers that inject a
stand-in pass one with the signature of the model's own rasterizer (rasterization or
rasterization_2dgs); the wrapper adapts it the same way.
"""

from __future__ import annotations

import functools
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

RenderFn = Callable[..., Tuple[Any, Any, Dict[str, Any]]]

MODEL_JSON = 'model.json'
MODEL_TYPES = ('3dgs', '2dgs')
RASTERIZE_MODES = ('classic', 'antialiased')


def gsplat_render(**kwargs):
    from gsplat import rasterization  # imported lazily: needs CUDA at call time

    return rasterization(**kwargs)


def gsplat_render_2dgs(**kwargs):
    from gsplat import rasterization_2dgs  # imported lazily: needs CUDA at call time

    return rasterization_2dgs(**kwargs)


@dataclass(frozen=True)
class ModelSpec:
    """How a splat's Gaussians are rasterized; travels with the PLY as model.json."""
    type: str = '3dgs'
    rasterize_mode: str = 'classic'

    def __post_init__(self):
        if self.type not in MODEL_TYPES:
            raise ValueError(f'model type {self.type!r}: one of {MODEL_TYPES}')
        if self.rasterize_mode not in RASTERIZE_MODES:
            raise ValueError(f'rasterize_mode {self.rasterize_mode!r}: one of {RASTERIZE_MODES}')
        if self.type == '2dgs' and self.rasterize_mode != 'classic':
            raise ValueError('2dgs has no antialiased mode')

    @classmethod
    def from_cfg(cls, cfg) -> 'ModelSpec':
        return cls(cfg.model.type, cfg.model.rasterize_mode)

    @property
    def is_default(self) -> bool:
        return self == ModelSpec()


def model_json_path(ply: Path) -> Path:
    return Path(ply).parent / MODEL_JSON


def write_model_spec(spec: ModelSpec, ply: Path, sh_degree: Optional[int] = None) -> Path:
    path = model_json_path(ply)
    data = {'type': spec.type, 'rasterize_mode': spec.rasterize_mode, 'ply': Path(ply).name}
    if sh_degree is not None:
        data['sh_degree'] = int(sh_degree)
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_text(json.dumps(data, indent=2) + '\n')
    tmp.replace(path)
    return path


def read_model_spec(ply: Path) -> ModelSpec:
    """The spec in model.json next to `ply`; 3dgs / classic if there is none."""
    path = model_json_path(ply)
    if not path.is_file():
        return ModelSpec()
    d = json.loads(path.read_text())
    return ModelSpec(d.get('type', '3dgs'), d.get('rasterize_mode', 'classic'))


def _render_2dgs(raster_2dgs, **kw):
    kw.pop('rasterize_mode', None)          # not a rasterization_2dgs argument
    colors, alphas, normals, normals_from_depth, distort, median, info = raster_2dgs(**kw)
    info = dict(info)
    info.update({'2dgs_normals': normals, '2dgs_normals_from_depth': normals_from_depth,
                 '2dgs_distort': distort, '2dgs_median': median})
    return colors, alphas, info


def model_render_fn(spec: ModelSpec, render_fn: Optional[Callable] = None) -> RenderFn:
    """A RenderFn (rasterization's signature and return) for a splat of this spec.

    `render_fn` replaces gsplat's rasterizer for this model type (tests): a
    rasterization-like function for 3dgs, a rasterization_2dgs-like one for 2dgs."""
    if spec.type == '2dgs':
        return functools.partial(_render_2dgs, render_fn or gsplat_render_2dgs)
    fn = render_fn or gsplat_render
    if spec.rasterize_mode != 'classic':
        return functools.partial(fn, rasterize_mode=spec.rasterize_mode)
    return fn
