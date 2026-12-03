"""The browser viewer: loading, camera math, render modes (CPU stand-in renderer), and
the viser server coming up and serving its page."""

import math
import socket
import threading
import time
import urllib.request

import numpy as np
import pytest

torch = pytest.importorskip('torch')

from conftest import R_LINK_FROM_OPTICAL, fake_render  # noqa: E402
from gs_explore.core.gaussians import save_ply  # noqa: E402
from gs_explore.viewer import (SplatView, image_size, pinhole_K, quat_wxyz_to_matrix,  # noqa: E402
                               resolve_ply)


def _ply(path):
    from test_training import _small_model
    save_ply(_small_model(), path)
    return path


def _cam_looking_at_origin():
    T = np.eye(4)
    T[:3, :3] = R_LINK_FROM_OPTICAL            # optical axis along +x (world)
    T[:3, 3] = [-2.0, 0.0, 0.5]
    return T


def test_resolve_ply_prefers_final(tmp_path):
    (tmp_path / 'map_latest.ply').write_bytes(b'x')
    assert resolve_ply(tmp_path).name == 'map_latest.ply'
    (tmp_path / 'map_final.ply').write_bytes(b'x')
    assert resolve_ply(tmp_path).name == 'map_final.ply'
    with pytest.raises(FileNotFoundError):
        resolve_ply(tmp_path / 'nope')


def test_camera_math():
    assert np.allclose(quat_wxyz_to_matrix([1, 0, 0, 0]), np.eye(3))
    R = quat_wxyz_to_matrix([math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)])
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])
    K = pinhole_K(math.pi / 2, 200, 100)
    assert K[1, 1] == pytest.approx(50) and K[0, 2] == 100
    assert image_size(2.0, 960) == (960, 480) and image_size(0.5, 960) == (480, 960)
    assert image_size(0.0, 320)[0] == 320


def test_render_modes(tmp_path):
    view = SplatView(_ply(tmp_path / 'm.ply'), 'cpu', fake_render)
    assert view.num_gaussians > 0 and view.sh_degree >= 0
    T = _cam_looking_at_origin()
    for mode in ('RGB', 'Depth', 'Opacity'):
        img = view.render(T, math.radians(60), 32, 24, mode)
        assert img.shape == (24, 32, 3) and img.dtype == np.uint8
        assert img.max() > 0, mode
    empty = view.render(T, math.radians(60), 32, 24, 'RGB', min_opacity=1.0)
    assert empty.max() == 0
    with pytest.raises(ValueError):
        view.render(T, 1.0, 8, 8, 'Nope')


def test_reload_on_change(tmp_path):
    p = _ply(tmp_path / 'm.ply')
    view = SplatView(p, 'cpu', fake_render)
    assert not view.changed_on_disk()
    time.sleep(0.01)
    _ply(p)
    import os
    os.utime(p, (time.time() + 5, time.time() + 5))
    assert view.changed_on_disk()
    view.load(p)
    assert not view.changed_on_disk()


def test_server_serves_page(tmp_path):
    pytest.importorskip('viser')
    from gs_explore.viewer import serve

    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    stop = threading.Event()
    th = threading.Thread(target=serve, args=(_ply(tmp_path / 'm.ply'),),
                          kwargs=dict(host='127.0.0.1', port=port, device='cpu',
                                      render_fn=fake_render, stop=stop), daemon=True)
    th.start()
    try:
        for _ in range(100):
            try:
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=1) as r:
                    assert r.status == 200 and b'<html' in r.read().lower()
                    break
            except OSError:
                time.sleep(0.1)
        else:
            pytest.fail('viewer never answered')
    finally:
        stop.set()
        th.join(10)
    assert not th.is_alive()
