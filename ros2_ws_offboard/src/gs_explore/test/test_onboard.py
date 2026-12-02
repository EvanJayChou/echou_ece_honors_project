"""Onboard planner pieces (proxy, backends, ROS-free node logic) and the NRP batch stages.

CPU only: the gaussmi paths use the stand-in renderer from conftest.
"""

import json
import math
import subprocess
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import torch

from conftest import CONFIG_DIR, fake_render, small_intrinsics
from gs_explore.core.config import ConfigError, load_config
from gs_explore.core.geometry import planar_pose
from gs_explore.core.proxy import ViewCountProxy, directional_coeffs_np
from gs_explore.core.runpkg import RunPackage
from gs_explore.core.uncertainty import directional_coeffs
from gs_explore.offline import batch
from gs_explore.offline.proxy_eval import proxy_eval, rank_agreement
from gs_explore.offline.store import LocalStore, S3Store, open_store
from gs_explore.online.session import PlanningSession
from gs_explore.online.transport import ReplayTransport
from gs_explore.ros.bridge import CycleGate, FrameAssembler, image_to_numpy
from test_training import _offline_cfg, _online_cfg, _packages, make_package

PKG_ROOT = Path(__file__).resolve().parents[1]


def _proxy_cfg(method='proxy'):
    cfg = _online_cfg()
    cfg.uncertainty.method = method
    cfg.uncertainty.proxy.voxel_m = 0.25
    cfg.uncertainty.proxy.depth_stride = 2
    return cfg


def _flat_wall_depth(intr, dist=2.0):
    return np.full((intr.height, intr.width), dist, dtype=np.float32)


# ── configs ──
def test_onboard_configs_load_and_differ_only_in_method():
    g = load_config(CONFIG_DIR / 'onboard.yaml', expect_mode='online')
    p = load_config(CONFIG_DIR / 'onboard_proxy.yaml', expect_mode='online')
    assert g.uncertainty.method == 'gaussmi' and g.uncertainty.log_proxy
    assert p.uncertainty.method == 'proxy'
    for section in ('keyframes', 'camera', 'planner', 'mission', 'online', 'ros'):
        assert getattr(g, section) == getattr(p, section), section
    assert g.uncertainty.proxy == p.uncertainty.proxy


def test_proxy_config_needs_no_training_budget(tmp_path):
    import yaml
    data = yaml.safe_load((CONFIG_DIR / 'onboard_proxy.yaml').read_text())
    del data['train']['iters_per_cycle']
    (tmp_path / 'p.yaml').write_text(yaml.safe_dump(data))
    load_config(tmp_path / 'p.yaml')
    data['uncertainty']['method'] = 'gaussmi'
    (tmp_path / 'g.yaml').write_text(yaml.safe_dump(data))
    with pytest.raises(ConfigError, match='iters_per_cycle'):
        load_config(tmp_path / 'g.yaml')


# ── proxy ──
def test_directional_coeffs_match_torch_version():
    rng = np.random.default_rng(0)
    pts, cams = rng.normal(size=(50, 3)), rng.normal(size=(3, 3))
    ref = directional_coeffs(torch.as_tensor(pts), torch.as_tensor(cams)).numpy()
    assert np.allclose(directional_coeffs_np(pts, cams), ref)


def test_proxy_counts_once_per_keyframe_and_by_direction():
    intr = small_intrinsics()
    K = intr.K()
    px = ViewCountProxy(0.25, 3.0, 1, 0.3, 6.0)
    # optical z along world +x: camera looks at a wall 2 m away in +x
    T = planar_pose(0, 0, 1.0, 0.0) @ np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])
    px.integrate(_flat_wall_depth(intr), K, T)
    n1 = px.num_voxels
    assert n1 > 0
    assert px.counts[:, 0].max() <= 1.0 + 1e-9            # once per keyframe, even with many pixels
    assert px.counts[:, 0].sum() > 0 and px.counts[:, 2].sum() == 0   # seen along +x only
    px.integrate(_flat_wall_depth(intr), K, T)
    assert px.num_voxels == n1
    assert px.counts[:, 0].max() <= 2.0 + 1e-9
    u = px.uncertainty_at(np.array([[2.0, 0.0, 1.0], [-5.0, -5.0, -5.0]]))
    assert u[0] < 1.0 and u[1] == 1.0


def test_proxy_prefers_new_directions_and_handles_occlusion():
    intr = small_intrinsics()
    K = intr.K()
    R_opt = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])
    px = ViewCountProxy(0.25, 1.0, 1, 0.3, 6.0)
    T_seen = planar_pose(0, 0, 1.0, 0.0) @ R_opt
    for _ in range(4):
        px.integrate(_flat_wall_depth(intr), K, T_seen)
    # Same wall, from the same direction vs. obliquely (adds +y component): less info when repeated.
    T_side = planar_pose(0, -1.5, 1.0, math.atan2(1.5, 2.0)) @ R_opt
    info = px.information(np.stack([T_seen, T_side]), K, intr.width, intr.height)
    assert info[1] > info[0] >= 0
    # Looking away from everything: nothing mapped in view -> unseen_pixel_value (0).
    T_away = planar_pose(0, 0, 1.0, math.pi) @ R_opt
    assert px.information(T_away[None], K, intr.width, intr.height)[0] == 0.0

    # Occlusion: a fresh near voxel in front of the well-seen wall hides it.
    occ = ViewCountProxy(0.25, 1.0, 1, 0.3, 6.0, max_footprint_px=8)
    occ.keys, occ.centers, occ.counts = px.keys.copy(), px.centers.copy(), px.counts.copy()
    before = occ.information(T_seen[None], K, intr.width, intr.height)[0]
    # Seen once, from the side (camera at y = -1 facing +y): a point at (0.6, 0, 1), which is
    # 0.6 m straight ahead of T_seen and never seen along +x.
    near = np.zeros((intr.height, intr.width), np.float32)
    near[intr.height // 2 - 1:intr.height // 2 + 1, intr.width // 2 - 1:intr.width // 2 + 1] = 1.0
    occ.integrate(near, K, planar_pose(0.6, -1.0, 1.0, math.pi / 2) @ R_opt)
    after = occ.information(T_seen[None], K, intr.width, intr.height)[0]
    assert after > before


def test_proxy_done_rule():
    intr = small_intrinsics()
    K = intr.K()
    R_opt = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.]])
    px = ViewCountProxy(0.25, 0.5, 1, 0.3, 6.0, done_prob=0.4, done_fraction=0.5, done_smoothing=0.0)
    assert px.done()[2] is False
    T = planar_pose(0, 0, 1.0, 0.0) @ R_opt
    for _ in range(3):
        px.integrate(_flat_wall_depth(intr), K, T)
    raw, smooth, done = px.done()
    assert raw > 0.5 and done


# ── session backends ──
def test_proxy_session_runs_without_torch():
    code = f"""
import sys
sys.path.insert(0, {str(PKG_ROOT)!r})
from gs_explore.core.config import load_config
from gs_explore.online.session import PlanningSession
import numpy as np
cfg = load_config({str(CONFIG_DIR / 'onboard_proxy.yaml')!r})
PlanningSession(cfg, np.eye(4))
assert 'torch' not in sys.modules, 'proxy session imported torch'
"""
    subprocess.run([sys.executable, '-c', code], check=True)


def test_replay_with_proxy_backend_picks_reachable_goals(tmp_path):
    cfg = _proxy_cfg()
    run = make_package(tmp_path, 'r', 'teleop', n=12, period_s=5.0)
    session = PlanningSession(cfg, run.T_base_cam, out_dir=tmp_path / 'o')
    decisions = session.run(ReplayTransport(run, cfg.replay.cycle_period_s))
    goals = [d for d in decisions if d.reason == 'goal']
    assert goals and all(d.method == 'proxy' for d in decisions)
    trav = session.grid.traversable(cfg.planner.footprint_inflation_m)
    for d in goals:
        rc, inside = session.grid.world_to_cell(np.array([d.goal[:2]]))
        assert inside[0] and trav[rc[0, 0], rc[0, 1]]
        assert len(d.candidates[0]) == 7
        assert all(r[4] == r[6] for r in d.candidates)        # proxy info is the info


def test_gaussmi_session_logs_proxy_scores(tmp_path):
    cfg = _online_cfg()
    cfg.uncertainty.log_proxy = True
    cfg.uncertainty.proxy.voxel_m, cfg.uncertainty.proxy.depth_stride = 0.25, 2
    run = make_package(tmp_path, 'r', 'teleop', n=12, period_s=5.0)
    session = PlanningSession(cfg, run.T_base_cam, render_fn=fake_render,
                              generator=torch.Generator().manual_seed(0))
    decisions = session.run(ReplayTransport(run, cfg.replay.cycle_period_s))
    goals = [d for d in decisions if d.reason == 'goal']
    assert goals and goals[0].method == 'gaussmi'
    assert all(np.isfinite(r[6]) for d in goals for r in d.candidates)
    assert 'score_proxy' in goals[0].timings_s


def test_idle_cycles_end_the_session(tmp_path):
    cfg = _proxy_cfg()
    cfg.online.max_idle_cycles = 2
    cfg.planner.grid_extent_m = 0.5                          # nowhere to go
    run = make_package(tmp_path, 'r', 'teleop', n=12, period_s=5.0)
    decisions = PlanningSession(cfg, run.T_base_cam).run(ReplayTransport(run, 5.0))
    assert len(decisions) == 2 and all(d.goal is None for d in decisions)


# ── ROS-free node logic ──
def _img(arr, enc, pad=0):
    h, w = arr.shape[:2]
    raw = np.ascontiguousarray(arr).view(np.uint8).reshape(h, -1)
    raw = np.hstack([raw, np.zeros((h, pad), np.uint8)])
    return SimpleNamespace(encoding=enc, height=h, width=w, step=raw.shape[1], is_bigendian=0,
                           data=raw.tobytes())


def test_image_to_numpy_handles_encodings_and_padding():
    rgb = np.random.default_rng(0).integers(0, 255, (4, 5, 3), dtype=np.uint8)
    assert np.array_equal(image_to_numpy(_img(rgb, 'rgb8', pad=3)), rgb)
    assert np.array_equal(image_to_numpy(_img(rgb[:, :, ::-1], 'bgr8', pad=1)), rgb)
    mm = np.array([[1000, 0], [2500, 65535]], dtype='<u2')
    assert np.allclose(image_to_numpy(_img(mm, '16UC1', pad=2)), mm * 0.001)
    m = np.array([[1.5, np.nan]], dtype='<f4')
    assert np.allclose(image_to_numpy(_img(m, '32FC1')), [[1.5, 0.0]])
    with pytest.raises(ValueError):
        image_to_numpy(_img(rgb, 'yuv422'))


def test_frame_assembler_pairs_by_stamp():
    intr = small_intrinsics()
    fa = FrameAssembler(0.001, max_pending=2)
    rgb = np.zeros((intr.height, intr.width, 3), np.uint8)
    depth = np.ones((intr.height, intr.width), np.float32)
    for s in (30, 10):
        fa.add('color', s, rgb)
        fa.add('depth', s, depth)
        fa.add('info', s, intr)
        fa.add('pose', s, np.eye(4))
    fa.add('color', 40, rgb)                          # incomplete
    out = fa.drain()
    assert [f.stamp_ns for f in out] == [10, 30] and fa.drain() == []
    for s in (50, 60, 70):
        fa.add('color', s, rgb)
    assert fa.dropped == 2                             # 40 and 50 fell out of the window
    with pytest.raises(ValueError, match='disagree'):
        fa.add('color', 80, rgb)
        fa.add('depth', 80, depth[:-1])
        fa.add('info', 80, intr)
        fa.add('pose', 80, np.eye(4))


class FakeClock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def _ready_within(gate, timeout=1.0):
    res = []
    th = threading.Thread(target=lambda: res.append(gate.wait_ready(poll_s=0.01)), daemon=True)
    th.start()
    th.join(timeout)
    return res[0] if res else None


def test_cycle_gate_stop_and_go():
    clk = FakeClock()
    g = CycleGate(publish_goals=True, settle_s=1.0, shadow_period_s=20.0, clock=clk)
    assert _ready_within(g, 0.1) is None                  # not started
    g.start()
    assert _ready_within(g) is True
    g.cycle_started()
    g.goal_sent()
    assert _ready_within(g, 0.1) is None                  # navigating
    g.goal_finished('arrived')
    assert _ready_within(g, 0.1) is None                  # settling
    clk.t += 1.01
    assert _ready_within(g) is True
    clk.t += 5
    assert g.elapsed_s() == pytest.approx(6.01)
    g.end()
    assert _ready_within(g) is False


def test_cycle_gate_shadow_period():
    clk = FakeClock()
    g = CycleGate(publish_goals=False, settle_s=1.0, shadow_period_s=20.0, clock=clk)
    g.start()
    assert _ready_within(g) is True
    g.cycle_started()
    clk.t += 19
    assert _ready_within(g, 0.1) is None
    clk.t += 1.5
    assert _ready_within(g) is True


# ── store ──
def test_local_store_roundtrip_and_marker_last(tmp_path):
    src = tmp_path / 'src'
    (src / 'rgb').mkdir(parents=True)
    for name in ('manifest.yaml', 'rgb/0.png', 'a.txt', 'DONE'):
        (src / name).write_text(name)
    order = []

    class Spy(LocalStore):
        def put_file(self, s, key):
            order.append(key.split('/', 2)[-1])
            super().put_file(s, key)

    st = Spy(tmp_path / 'store')
    assert st.put_tree(src, 'runs/r1') == 4
    assert set(order[-2:]) == {'manifest.yaml', 'DONE'}
    assert st.exists('runs/r1/manifest.yaml') and not st.exists('runs/r2')
    assert st.get_tree('runs/r1', tmp_path / 'dst') == 4
    assert (tmp_path / 'dst' / 'rgb' / '0.png').read_text() == 'rgb/0.png'
    assert st.get_tree('runs/missing', tmp_path / 'x') == 0
    assert isinstance(open_store(str(tmp_path)), LocalStore)
    with pytest.raises(ValueError):
        open_store('gs://bucket/x')


class FakeS3:
    def __init__(self):
        self.objects = {}

    def list_objects_v2(self, Bucket, Prefix, MaxKeys=1000, ContinuationToken=None):
        keys = sorted(k for (b, k) in self.objects if b == Bucket and k.startswith(Prefix))
        start = int(ContinuationToken or 0)
        page = keys[start:start + min(MaxKeys, 2)]                # tiny pages: test paging
        more = start + len(page) < len(keys)
        return {'KeyCount': len(page), 'Contents': [{'Key': k} for k in page],
                'IsTruncated': more, 'NextContinuationToken': str(start + len(page)) if more else None}

    def upload_file(self, src, bucket, key):
        self.objects[(bucket, key)] = Path(src).read_bytes()

    def download_file(self, bucket, key, dst):
        Path(dst).write_bytes(self.objects[(bucket, key)])


def test_s3_store_with_prefix_and_paging(tmp_path):
    src = tmp_path / 'bag'
    src.mkdir()
    for i in range(5):
        (src / f'{i}.bin').write_bytes(bytes([i]))
    s3 = FakeS3()
    st = S3Store('s3://bkt/team4/data', client=s3)
    st.put_tree(src, 'bags/b1')
    assert ('bkt', 'team4/data/bags/b1/3.bin') in s3.objects
    assert st.exists('bags/b1') and not st.exists('bags/b2')
    assert st.get_tree('bags/b1', tmp_path / 'out') == 5
    assert (tmp_path / 'out' / '4.bin').read_bytes() == bytes([4])


# ── batch stages ──
def test_prep_stage_exports_aligns_and_is_idempotent(tmp_path):
    from rover_bag import write_bag, write_glim_dump

    cfg = load_config(CONFIG_DIR / 'offline.yaml')
    intr = small_intrinsics()
    store = LocalStore(tmp_path / 'store')
    for name in ('heldbag', 'runbag'):
        dec = [(1.0, json.dumps({'cycle': 1, 'reason': 'goal', 'stamp_ns': 1,
                                 'candidates': [[0, 0, 0, 1, 0.5, 0.5, 0.4]]}))] \
            if name == 'runbag' else ()
        write_bag(tmp_path / 'local' / name, intr, decisions=dec)
        write_glim_dump(tmp_path / 'local' / f'{name}_glim')
        store.put_tree(tmp_path / 'local' / name, f'bags/{name}')
        store.put_file(tmp_path / 'local' / f'{name}_glim' / 'traj_lidar.txt',
                       f'bags/{name}_glim/traj_lidar.txt')
    batch.prep(cfg, store, 'heldbag', 'held', 'heldout', 's1', None, tmp_path / 'scratch1')
    key = batch.prep(cfg, store, 'runbag', 'run1', 'nbv', 's1', 'held', tmp_path / 'scratch2')
    assert key == 'runs/run1' and store.exists('runs/run1/alignment.yaml')
    assert not store.exists('runs/run1/run1.alignment.yaml')
    run = RunPackage(store.root / 'runs' / 'run1')
    assert run.load_alignment()['reference_run_id'] == 'held'
    assert run.manifest['decisions'] == 1 and run.decisions()[0]['cycle'] == 1
    # done: a second call downloads nothing
    batch.prep(cfg, store, 'runbag', 'run1', 'nbv', 's1', 'held', tmp_path / 'scratch3')
    assert not (tmp_path / 'scratch3').exists()


def test_retrain_and_proxy_eval_stages(tmp_path):
    cfg = _offline_cfg(iters=10)
    run, held = _packages(tmp_path / 'local')
    store = LocalStore(tmp_path / 'store')
    store.put_tree(run.root, 'runs/run1')
    store.put_tree(held.root, 'runs/held')
    on = _proxy_cfg('gaussmi')
    with pytest.raises(FileNotFoundError, match='stage 2'):
        batch.proxy_eval_stage(on, store, 'run1', 0, tmp_path / 's0', 20.0, 3, fake_render)
    key = batch.retrain_stage(cfg, store, 'run1', 'held', 0, tmp_path / 's1', fake_render)
    assert store.exists(f'{key}/DONE') and store.exists(f'{key}/point_cloud.ply')
    key = batch.proxy_eval_stage(on, store, 'run1', 0, tmp_path / 's2', 20.0, 3, fake_render)
    summary = json.loads((store.root / key / 'summary.json').read_text())
    assert summary['decision_source'] == 'periodic' and summary['num_decisions'] >= 1
    assert summary['spearman'] is not None and -1 <= summary['spearman']['mean'] <= 1


def test_proxy_eval_uses_recorded_decisions(tmp_path):
    cfg = _offline_cfg(iters=10)
    run, held = _packages(tmp_path)
    from gs_explore.offline.retrain import retrain
    out = retrain(cfg, run.root, held.root, tmp_path / 'results', 0, render_fn=fake_render)
    stamps = run.stamps_ns()
    cands = [[x, y, yaw, 1.0, 0.1 * k, 0.1 * k, 0.0]
             for k, (x, y, yaw) in enumerate([(0.3, 0.0, 0.0), (-0.3, 0.2, 1.5), (0.0, -0.4, 3.0),
                                              (0.5, 0.3, -1.0)])]
    lines = [json.dumps({'cycle': c, 'reason': 'goal', 'stamp_ns': int(stamps[i]),
                         'newest_keyframe_stamp_ns': int(stamps[i]), 'candidates': cands})
             for c, i in ((1, 4), (2, 8))]
    lines.append(json.dumps({'cycle': 3, 'reason': 'done', 'stamp_ns': int(stamps[-1])}))
    (run.root / 'decisions.jsonl').write_text('\n'.join(lines) + '\n')
    on = _proxy_cfg('gaussmi')
    pe = proxy_eval(on, run.root, out / 'point_cloud.ply', tmp_path / 'pe', top_k=2,
                    render_fn=fake_render, device='cpu')
    s = json.loads((pe / 'summary.json').read_text())
    assert s['decision_source'] == 'recorded' and s['num_decisions'] == 2
    assert s['recorded_vs_proxy_spearman'] is not None
    rows = (pe / 'per_candidate.csv').read_text().splitlines()
    assert len(rows) == 1 + 2 * 4


def test_rank_agreement():
    a = np.array([1.0, 2.0, 3.0, 4.0])
    r = rank_agreement(a, a * 2, top_k=2)
    assert r['spearman'] == pytest.approx(1) and r['top1_agree'] == 1 and r['regret'] == 0
    r = rank_agreement(a, -a, top_k=2)
    assert r['spearman'] == pytest.approx(-1) and r['top1_agree'] == 0
    assert r['regret'] == pytest.approx(0.75) and r['top2_overlap'] == 0
    assert math.isnan(rank_agreement(a, np.ones(4), 2)['spearman'])


def test_selftest_accepts_the_onboard_config():
    from gs_explore.core.selftest import run_selftest

    cfg = load_config(CONFIG_DIR / 'onboard.yaml')
    cfg.strategy.type = 'none'            # gsplat's strategies need CUDA
    res = run_selftest(cfg, 'cpu', iters=40, n_views=6, width=32, height=24,
                       render_fn=fake_render, psnr_floor=0.0, n_gaussians=300)
    assert res['iters'] == 40


# ── live mapping (teleop_3dgs.sh) ──
def test_live_mapper_trains_renders_and_saves(tmp_path):
    from conftest import scene_frames
    from gs_explore.online.live import LiveMapper
    from gs_explore.online.transport import ObservedFrame

    cfg = _online_cfg()
    intr = small_intrinsics()
    m = LiveMapper(cfg, render_fn=fake_render, generator=torch.Generator().manual_seed(0))
    assert m.panel() == (None, None) and m.save(tmp_path / 'x.ply') is None
    frames = [ObservedFrame(i + 1, rgb, depth, T, intr)
              for i, (T, rgb, depth) in enumerate(scene_frames(6, intr))]
    assert m.ingest(frames[:3]) == 3
    step = m.trainer.step_count
    m.refine(4)
    assert m.trainer.step_count == step + 4
    assert m.ingest(frames[3:]) == 3
    panel, score = m.panel()
    assert panel.shape == (intr.height, 3 * intr.width, 3) and panel.dtype == np.uint8
    assert np.array_equal(panel[:, :intr.width], frames[-1].rgb) and np.isfinite(score)
    xyz, rgb = m.cloud(max_points=10, min_opacity=0.0)
    assert xyz.shape == (10, 3) and rgb.dtype == np.uint8
    st = m.status()
    assert st['keyframes'] == 6 and st['gaussians'] > 0 and st['loss'] is not None
    assert m.save(tmp_path / 'm.ply').is_file()


def test_information_image_matches_information():
    from test_training import _small_model
    from gs_explore.core.uncertainty import GaussMI

    cfg = load_config(CONFIG_DIR / 'onboard.yaml').uncertainty
    params = _small_model()
    g = GaussMI(cfg, fake_render, 0)
    intr = small_intrinsics()
    T = torch.as_tensor(np.stack([planar_pose(0, 0, 1.0, a) @ np.array(
        [[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.]]) for a in (0.0, 1.0)]),
        dtype=torch.float32)
    K = torch.as_tensor(intr.K(), dtype=torch.float32)
    img = g.information_image(params, T, K, intr.width, intr.height)
    assert img.shape == (2, intr.height, intr.width)
    assert torch.allclose(img.mean(dim=(1, 2)), g.information(params, T, K, intr.width, intr.height))
