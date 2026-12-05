"""Gaussian parameters, initialization from RGB-D, appending, and PLY I/O.

Parameters follow gsplat's simple_trainer convention so gsplat's strategies can edit
them: means [N,3], scales [N,3] (log), quats [N,4] (wxyz, unnormalized), opacities [N]
(logit), sh0 [N,1,3], shN [N,K-1,3]. One extra, non-trainable entry rides along:
`reli` [N,4], the GauSS-MI reliability log-odds (core/uncertainty.py). Because gsplat's
densification ops edit every entry of the dict, split/duplicated/relocated Gaussians
inherit their parent's reliability instead of desynchronizing.
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional

import numpy as np
import torch

from gs_explore.core.geometry import backproject_depth

SH_C0 = 0.28209479177387814
RELI_CHANNELS = 4
TRAINABLE = ('means', 'scales', 'quats', 'opacities', 'sh0', 'shN')


def rgb_to_sh0(rgb: torch.Tensor) -> torch.Tensor:
    return (rgb - 0.5) / SH_C0


def sh0_to_rgb(sh0: torch.Tensor) -> torch.Tensor:
    return sh0 * SH_C0 + 0.5


def num_sh_bases(degree: int) -> int:
    return (degree + 1) ** 2


def backproject_rgbd(rgb: np.ndarray, depth_m: np.ndarray, K: np.ndarray,
                     T_world_cam: np.ndarray, stride: int, depth_min: float,
                     depth_max: float, mask: Optional[np.ndarray] = None,
                     return_pixels: bool = False):
    """Sample every `stride`-th pixel with valid depth (and mask[v, u], if given).

    Returns world points (M,3), colors in [0,1] (M,3), and a per-point radius (M,):
    the footprint of one sample (stride pixels) at its depth; with return_pixels, also
    the sampled pixels (v, u).
    """
    pts, v, u, z = backproject_depth(depth_m, K, T_world_cam, stride, depth_min, depth_max)
    if mask is not None:
        keep = mask[v, u]
        pts, v, u, z = pts[keep], v[keep], u[keep], z[keep]
    colors = rgb[v, u].astype(np.float32) / 255.0
    radius = z * stride / (0.5 * (K[0, 0] + K[1, 1])) * 0.5
    out = (pts.astype(np.float32), colors, radius.astype(np.float32))
    return out + ((v, u),) if return_pixels else out


def surfel_quats(depth_m: np.ndarray, K: np.ndarray, T_world_cam: np.ndarray,
                 v: np.ndarray, u: np.ndarray, step: int = 2) -> np.ndarray:
    """(M, 4) wxyz orientations for 2DGS surfels seeded at pixels (v, u): the surfel's
    normal (its local z axis) is the depth map's surface normal there (central differences
    `step` pixels apart), turned towards the camera; where a neighbour has no depth, the
    surfel faces the camera. A floor seen at a grazing angle starts flat on the floor."""
    h, w = depth_m.shape
    v, u = np.asarray(v), np.asarray(u)

    def cam_pt(vv, uu):
        vv, uu = np.clip(vv, 0, h - 1), np.clip(uu, 0, w - 1)
        z = depth_m[vv, uu]
        return np.stack([(uu - K[0, 2]) / K[0, 0] * z, (vv - K[1, 2]) / K[1, 1] * z, z], -1), z

    pr, zr = cam_pt(v, u + step)
    pl, zl = cam_pt(v, u - step)
    pd, zd = cam_pt(v + step, u)
    pu, zu = cam_pt(v - step, u)
    inside = (u - step >= 0) & (u + step < w) & (v - step >= 0) & (v + step < h)
    ok = inside & (zr > 0) & (zl > 0) & (zd > 0) & (zu > 0)
    n = np.cross(pr - pl, pd - pu)
    norm = np.linalg.norm(n, axis=-1, keepdims=True)
    ok &= norm[:, 0] > 1e-12
    n = np.where(ok[:, None], n / np.maximum(norm, 1e-12), 0.0)
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))], -1)
    ray /= np.linalg.norm(ray, axis=-1, keepdims=True)
    n = np.where((np.sum(n * ray, -1) > 0)[:, None], -n, n)        # face the camera
    n = np.where(ok[:, None], n, -ray)
    n = n @ np.asarray(T_world_cam)[:3, :3].T                        # world frame
    # shortest rotation taking +z to n: q = normalize([1 + n_z, -n_y, n_x, 0])
    q = np.stack([1.0 + n[:, 2], -n[:, 1], n[:, 0], np.zeros(len(n))], -1)
    flip = q[:, 0] < 1e-6                                            # n = -z: 180 deg about x
    q[flip] = [0.0, 1.0, 0.0, 0.0]
    return (q / np.linalg.norm(q, axis=-1, keepdims=True)).astype(np.float32)


def make_gaussians(points: np.ndarray, colors: np.ndarray, radius: np.ndarray,
                   sh_degree: int, init_opacity: float, device,
                   quats: Optional[np.ndarray] = None) -> Dict[str, torch.Tensor]:
    """Raw tensors (not Parameters) for new Gaussians (identity rotation unless `quats`,
    (n, 4) wxyz, is given)."""
    n = len(points)
    k = num_sh_bases(sh_degree)
    rad = np.maximum(radius, 1e-4)
    if quats is None:
        quats = torch.zeros((n, 4))
        quats[:, 0] = 1.0
    else:
        quats = torch.from_numpy(np.ascontiguousarray(quats, dtype=np.float32))
    return {
        'means': torch.from_numpy(points).float(),
        'scales': torch.log(torch.from_numpy(rad).float())[:, None].repeat(1, 3),
        'quats': quats,
        'opacities': torch.logit(torch.full((n,), float(init_opacity))),
        'sh0': rgb_to_sh0(torch.from_numpy(colors).float())[:, None, :],
        'shN': torch.zeros((n, k - 1, 3)),
        'reli': torch.zeros((n, RELI_CHANNELS)),
    } if n else _empty(sh_degree, device)


def _empty(sh_degree: int, device) -> Dict[str, torch.Tensor]:
    k = num_sh_bases(sh_degree)
    return {'means': torch.zeros((0, 3)), 'scales': torch.zeros((0, 3)),
            'quats': torch.zeros((0, 4)), 'opacities': torch.zeros((0,)),
            'sh0': torch.zeros((0, 1, 3)), 'shN': torch.zeros((0, k - 1, 3)),
            'reli': torch.zeros((0, RELI_CHANNELS))}


def to_parameters(tensors: Dict[str, torch.Tensor], device) -> torch.nn.ParameterDict:
    return torch.nn.ParameterDict({
        name: torch.nn.Parameter(t.to(device), requires_grad=name in TRAINABLE)
        for name, t in tensors.items()
    })


@torch.no_grad()
def append_gaussians(params: torch.nn.ParameterDict, optimizers: Dict[str, torch.optim.Optimizer],
                     new: Dict[str, torch.Tensor], strategy_state: Optional[dict] = None) -> None:
    """Concatenate new Gaussians, zero-extending Adam moments and per-Gaussian strategy
    state (e.g. the default strategy's grad2d/count), the way gsplat's own ops do."""
    n_old = params['means'].shape[0]
    n_new = new['means'].shape[0]
    if n_new == 0:
        return
    for name in list(params.keys()):
        old = params[name]
        add = new[name].to(old.device, old.dtype)
        p = torch.nn.Parameter(torch.cat([old.data, add]), requires_grad=old.requires_grad)
        params[name] = p
        opt = optimizers.get(name)
        if opt is None:
            continue
        state = opt.state.pop(old, {})
        for key, v in list(state.items()):
            if key != 'step' and torch.is_tensor(v) and v.dim() > 0 and v.shape[0] == n_old:
                state[key] = torch.cat([v, torch.zeros((n_new, *v.shape[1:]), device=v.device,
                                                       dtype=v.dtype)])
        opt.param_groups[0]['params'] = [p]
        if state:
            opt.state[p] = state
    if strategy_state:
        for key, v in list(strategy_state.items()):
            if torch.is_tensor(v) and v.dim() > 0 and v.shape[0] == n_old:
                strategy_state[key] = torch.cat(
                    [v, torch.zeros((n_new, *v.shape[1:]), device=v.device, dtype=v.dtype)])


@torch.no_grad()
def remove_gaussians(params: torch.nn.ParameterDict, optimizers: Dict[str, torch.optim.Optimizer],
                     keep: torch.Tensor, strategy_state: Optional[dict] = None) -> None:
    """Keep only Gaussians where `keep` (bool [N]) is true, slicing every entry, its Adam
    moments and per-Gaussian strategy state alike (the inverse of append_gaussians)."""
    n_old = params['means'].shape[0]
    for name in list(params.keys()):
        old = params[name]
        p = torch.nn.Parameter(old.data[keep], requires_grad=old.requires_grad)
        params[name] = p
        opt = optimizers.get(name)
        if opt is None:
            continue
        state = opt.state.pop(old, {})
        for key, v in list(state.items()):
            if key != 'step' and torch.is_tensor(v) and v.dim() > 0 and v.shape[0] == n_old:
                state[key] = v[keep]
        opt.param_groups[0]['params'] = [p]
        if state:
            opt.state[p] = state
    if strategy_state:
        for key, v in list(strategy_state.items()):
            if torch.is_tensor(v) and v.dim() > 0 and v.shape[0] == n_old:
                strategy_state[key] = v[keep]


def activated(params: torch.nn.ParameterDict) -> Dict[str, torch.Tensor]:
    return {
        'means': params['means'],
        'quats': params['quats'],
        'scales': torch.exp(params['scales']),
        'opacities': torch.sigmoid(params['opacities']),
        'colors': torch.cat([params['sh0'], params['shN']], dim=1),
    }


# ── PLY in the standard 3DGS layout (readable by common splat viewers) ─────────

def save_ply(params: torch.nn.ParameterDict, path: Path) -> None:
    means = params['means'].detach().cpu().numpy()
    n = len(means)
    sh0 = params['sh0'].detach().cpu().numpy().reshape(n, 3)
    # INRIA order: f_rest is channel-major ([N, 3, K-1] flattened).
    shN = params['shN'].detach().cpu().numpy().transpose(0, 2, 1).reshape(n, -1)
    cols = {
        'x': means[:, 0], 'y': means[:, 1], 'z': means[:, 2],
        'nx': np.zeros(n), 'ny': np.zeros(n), 'nz': np.zeros(n),
        **{f'f_dc_{i}': sh0[:, i] for i in range(3)},
        **{f'f_rest_{i}': shN[:, i] for i in range(shN.shape[1])},
        'opacity': params['opacities'].detach().cpu().numpy(),
        **{f'scale_{i}': params['scales'].detach().cpu().numpy()[:, i] for i in range(3)},
        **{f'rot_{i}': params['quats'].detach().cpu().numpy()[:, i] for i in range(4)},
    }
    dtype = np.dtype([(k, '<f4') for k in cols])
    data = np.empty(n, dtype=dtype)
    for k, v in cols.items():
        data[k] = v
    header = ['ply', 'format binary_little_endian 1.0', f'element vertex {n}']
    header += [f'property float {k}' for k in cols] + ['end_header']
    with open(path, 'wb') as fh:
        fh.write(('\n'.join(header) + '\n').encode('ascii'))
        fh.write(data.tobytes())


def load_ply(path: Path, device) -> torch.nn.ParameterDict:
    with open(path, 'rb') as fh:
        props, n = [], 0
        assert fh.readline().strip() == b'ply'
        while True:
            tok = fh.readline().decode('ascii').split()
            if tok[0] == 'element':
                n = int(tok[2])
            elif tok[0] == 'property':
                props.append(tok[2])
            elif tok[0] == 'end_header':
                break
        data = np.frombuffer(fh.read(), dtype=np.dtype([(p, '<f4') for p in props]), count=n)
    rest = sorted((p for p in props if p.startswith('f_rest_')), key=lambda p: int(p[7:]))
    k1 = len(rest) // 3
    t = lambda a: torch.from_numpy(np.ascontiguousarray(a, dtype=np.float32))  # noqa: E731
    tensors = {
        'means': t(np.stack([data['x'], data['y'], data['z']], 1)),
        'scales': t(np.stack([data[f'scale_{i}'] for i in range(3)], 1)),
        'quats': t(np.stack([data[f'rot_{i}'] for i in range(4)], 1)),
        'opacities': t(data['opacity']),
        'sh0': t(np.stack([data[f'f_dc_{i}'] for i in range(3)], 1))[:, None, :],
        'shN': t(np.stack([data[p] for p in rest], 1).reshape(n, 3, k1).transpose(0, 2, 1))
        if k1 else torch.zeros((n, 0, 3)),
        'reli': torch.zeros((n, RELI_CHANNELS)),
    }
    return to_parameters(tensors, device)
