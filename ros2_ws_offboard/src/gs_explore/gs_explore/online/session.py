"""The planning session: one stop-and-go cycle per call (design §4.4).

  1. keep the new frames that pass the shared keyframe rule
  2. seed Gaussians from their depth; fold their depth into the 2D grid
  3. Trainer.step(iters_per_cycle) under the cycle time limit
  4. update GauSS-MI reliability with each new keyframe
  5. stop if the reliable fraction passed done_fraction, or the mission budget is spent
  6. generate reachable candidates, render their information, pick the best score
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import List, Optional

import numpy as np
import torch

from gs_explore.core.config import Config
from gs_explore.core.gaussians import save_ply
from gs_explore.core.keyframes import KeyframeSelector, laplacian_variance
from gs_explore.core.occupancy import OccupancyGrid, integrate_depth
from gs_explore.core.render import RenderFn, gsplat_render
from gs_explore.core.trainer import Trainer, make_view
from gs_explore.core.uncertainty import GaussMI
from gs_explore.core.viewpoints import (candidate_camera_poses, generate_candidates,
                                        robot_planar_pose, score_candidates)
from gs_explore.online.transport import CycleInput, Decision, Transport


class PlanningSession:
    def __init__(self, cfg: Config, T_base_cam: np.ndarray, render_fn: Optional[RenderFn] = None,
                 out_dir: Optional[Path] = None, generator: Optional[torch.Generator] = None):
        if cfg.mode != 'online':
            raise ValueError('PlanningSession needs an online config')
        self.cfg = cfg
        self.T_base_cam = np.asarray(T_base_cam, dtype=np.float64)
        self.render_fn = render_fn or gsplat_render
        self.trainer = Trainer(cfg, cfg.devices.train, self.render_fn, total_iters=None,
                               generator=generator)
        self.score_device = torch.device(cfg.devices.score or cfg.devices.train)
        self.gaussmi = GaussMI(cfg.uncertainty, self.render_fn, cfg.model.sh_degree,
                               cfg.train.packed)
        self.selector = KeyframeSelector.from_cfg(cfg.keyframes)
        self.grid: Optional[OccupancyGrid] = None
        self.goals: List[tuple] = []
        self.cycle = 0
        self.rng = np.random.default_rng(cfg.seed)
        self.out_dir = Path(out_dir) if out_dir else None
        self.newest_stamp = 0

    def run(self, transport: Transport) -> List[Decision]:
        decisions = []
        try:
            while True:
                inp = transport.next_cycle()
                if inp is None:
                    break
                d = self.run_cycle(inp)
                transport.publish(d)
                decisions.append(d)
                if d.reason in ('done', 'budget'):
                    break
                m = self.cfg.mission
                if m.max_cycles is not None and self.cycle >= m.max_cycles:
                    break
        finally:
            transport.close()
        return decisions

    def run_cycle(self, inp: CycleInput) -> Decision:
        cfg, timings = self.cfg, {}
        t0 = time.monotonic()
        self.cycle += 1
        x, y, base_z, _ = robot_planar_pose(inp.T_world_base)
        if self.grid is None:
            p = cfg.planner
            self.grid = OccupancyGrid(p.grid_resolution_m, p.grid_extent_m, (x, y))

        # 1-2: keyframes, Gaussians, grid
        need_sharp = self.selector.needs_sharpness
        views = []
        for f in inp.frames:
            s = laplacian_variance(f.rgb) if need_sharp else None
            if not self.selector.consider(f.T_world_cam, s):
                continue
            views.append(make_view(f.rgb, f.depth_m, f.intrinsics, f.T_world_cam,
                                   cfg.camera.image_downscale, self.trainer.device, f.stamp_ns))
            self.newest_stamp = max(self.newest_stamp, f.stamp_ns)
        for v in views:
            fz = (v.T_np @ np.linalg.inv(self.T_base_cam))[2, 3]
            integrate_depth(self.grid, v.depth_np, v.K_np, v.T_np, fz,
                            tuple(cfg.planner.obstacle_band_m), cfg.planner.depth_stride,
                            cfg.camera.depth_min_m, cfg.camera.depth_max_m)
        self.trainer.add_views(views)
        timings['ingest'] = time.monotonic() - t0

        def decision(reason, **kw) -> Decision:
            timings['total'] = time.monotonic() - t0
            return Decision(cycle=self.cycle, stamp_ns=inp.stamp_ns, goal=kw.pop('goal', None),
                            reason=reason, num_gaussians=self.trainer.num_gaussians,
                            num_keyframes=len(self.trainer.views),
                            newest_keyframe_stamp_ns=self.newest_stamp, timings_s=timings, **kw)

        if not self.trainer.views:
            return decision('no_candidates')

        # 3: train
        t = time.monotonic()
        st = self.trainer.step(cfg.train.iters_per_cycle, cfg.train.cycle_time_limit_s)
        timings['train'] = time.monotonic() - t
        train = {'iters': st.iters, 'loss': st.loss_mean, 'hit_time_limit': st.hit_time_limit}

        # 4: reliability
        t = time.monotonic()
        for v in views:
            self.gaussmi.update(self.trainer.params, v)
        raw, smooth, done = self.gaussmi.done(self.trainer.params)
        timings['reliability'] = time.monotonic() - t
        common = dict(done_fraction=raw, done_fraction_smoothed=smooth, train=train)
        if self.out_dir and cfg.online and self.cycle % cfg.online.snapshot_every_cycles == 0:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            save_ply(self.trainer.params, self.out_dir / f'map_cycle{self.cycle:03d}.ply')

        # 5: termination
        if done:
            return decision('done', **common)
        if inp.elapsed_s >= cfg.mission.time_budget_s:
            return decision('budget', **common)

        # 6: candidates
        t = time.monotonic()
        p = cfg.planner
        trav = self.grid.traversable(p.footprint_inflation_m)
        dist = self.grid.path_distances((x, y), trav)
        cands = generate_candidates(self.grid, trav, dist, p, [(x, y), *self.goals], self.rng)
        timings['candidates'] = time.monotonic() - t
        if not cands:
            return decision('no_candidates', **common)
        t = time.monotonic()
        info = self._score_info(cands, base_z)
        timings['score'] = time.monotonic() - t
        scores = score_candidates(cands, info, p)
        order = np.argsort(-scores)
        best = cands[order[0]]
        self.goals.append((best.x, best.y))
        rows = [[c.x, c.y, c.yaw, c.path_m, float(i), float(s)]
                for c, i, s in zip(cands, info, scores)]
        return decision('goal', goal=(best.x, best.y, best.yaw), score=float(scores[order[0]]),
                        runner_up_score=float(scores[order[1]]) if len(order) > 1 else float('nan'),
                        num_candidates=len(cands), candidates=rows, **common)

    def _score_info(self, cands, base_z: float) -> np.ndarray:
        cfg = self.cfg
        dev = self.score_device
        params = self.trainer.params
        if dev != self.trainer.device:
            params = {k: v.detach().to(dev) for k, v in params.items()}
        ref = self.trainer.views[-1]
        ds = cfg.uncertainty.render_downscale
        h, w = ref.height // ds, ref.width // ds
        K = ref.K.to(dev).clone()
        K[0, 0] /= ds
        K[1, 1] /= ds
        K[:2, 2] = (K[:2, 2] + 0.5) / ds - 0.5          # same convention as Intrinsics.scaled
        poses = torch.as_tensor(candidate_camera_poses(cands, base_z, self.T_base_cam),
                                dtype=torch.float32, device=dev)
        out = []
        for i in range(0, len(cands), cfg.planner.score_batch):
            out.append(self.gaussmi.information(params, poses[i:i + cfg.planner.score_batch], K, w, h))
        return torch.cat(out).cpu().numpy()
