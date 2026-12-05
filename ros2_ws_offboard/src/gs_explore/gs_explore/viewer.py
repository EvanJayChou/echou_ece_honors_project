"""Interactive splat viewer: renders a 3DGS .ply with gsplat on this machine's GPU and
streams the frames to a browser page (viser). The browser only shows images, so it can be
the Jetson's own screen or any laptop on the same network.

    python -m gs_explore view /tmp/rover/live_map_<time>/        # map_final.ply, else map_latest.ply
    python -m gs_explore view splats/<run>/point_cloud.ply --watch
    -> open http://localhost:8080 (or http://<jetson-ip>:8080)

Modes: RGB, depth (near blue, far red) and opacity (white = solid, black = empty; shows
where the map has coverage). "Min opacity" hides faint Gaussians (floaters). --watch
reloads the file when it changes, e.g. map_latest.ply during a live run.

A model.json next to the .ply (written by `train`, `retrain` and `eval-splat`) says how
the splat was trained (3dgs | 2dgs, classic | antialiased rasterization); the viewer
renders it the same way. Without one, it is a 3DGS splat rendered classic.

"Go to keyframe" (when cameras.json sits next to the .ply, as the live mapper and
`train` write it) puts the view exactly where the rover's camera was. A splat is only
expected to look right near the views it was trained on; far from them (e.g. from
outside the room) any splat breaks up, so judge quality from the keyframes first.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np

log = logging.getLogger(__name__)

MODES = ('RGB', 'Depth', 'Opacity')
PLY_NAMES = ('map_final.ply', 'point_cloud.ply', 'map_latest.ply')   # looked for in a directory
SETTLE_S = 0.25          # camera still this long -> re-render the preview at full resolution
PREVIEW_SCALE = 0.5      # resolution while the camera moves


def resolve_ply(path) -> Path:
    p = Path(path)
    if p.is_dir():
        for name in PLY_NAMES:
            if (p / name).is_file():
                return p / name
        raise FileNotFoundError(f'no {" / ".join(PLY_NAMES)} in {p}')
    if not p.is_file():
        raise FileNotFoundError(f'not found: {p}')
    return p


def quat_wxyz_to_matrix(q) -> np.ndarray:
    w, x, y, z = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat_wxyz(R) -> np.ndarray:
    R = np.asarray(R, dtype=np.float64)
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1)
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(max(1 + R[i, i] - R[j, j] - R[k, k], 1e-12))
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.asarray(q)
    return q / np.linalg.norm(q)


def load_cameras(ply: Path) -> list:
    """Keyframe cameras from cameras.json next to the .ply ([] if absent or unreadable)."""
    import json

    f = Path(ply).parent / 'cameras.json'
    try:
        cams = json.loads(f.read_text())
        return [{'T': np.asarray(c['T_world_cam'], dtype=np.float64),
                 'fov_y': 2 * math.atan(0.5 * c['height'] / c['K'][1][1])} for c in cams]
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        return []


def pinhole_K(fov_y: float, width: int, height: int) -> np.ndarray:
    f = 0.5 * height / math.tan(0.5 * fov_y)
    return np.array([[f, 0.0, width / 2], [0.0, f, height / 2], [0.0, 0.0, 1.0]])


def image_size(aspect: float, max_side: int) -> tuple:
    """(width, height) with the longer side max_side."""
    aspect = aspect if aspect > 0 and math.isfinite(aspect) else 16 / 9
    if aspect >= 1:
        return max_side, max(1, round(max_side / aspect))
    return max(1, round(max_side * aspect)), max_side


class SplatView:
    """A loaded splat and a render(camera) -> uint8 image function. No viser in here."""

    def __init__(self, ply, device: str = 'cuda:0', render_fn=None):
        """render_fn replaces gsplat's rasterizer for the splat's model type (tests)."""
        import torch

        self.torch = torch
        self.device = torch.device(device)
        self._raster = render_fn
        self.lock = threading.Lock()
        self.load(ply)

    def load(self, ply) -> None:
        from gs_explore.core.gaussians import activated, load_ply
        from gs_explore.core.render import model_render_fn, read_model_spec

        ply = Path(ply)
        mtime = ply.stat().st_mtime
        spec = read_model_spec(ply)
        with self.torch.no_grad():
            a = {k: v.detach() for k, v in activated(load_ply(ply, self.device)).items()}
        deg = int(round(math.sqrt(a['colors'].shape[1]))) - 1
        cams = load_cameras(ply)
        fn = model_render_fn(spec, self._raster)
        with self.lock:
            self.a, self.sh_degree, self.ply, self.mtime, self.cameras = a, deg, ply, mtime, cams
            self.spec, self.render_fn = spec, fn
        log.info('loaded %s: %d Gaussians, SH degree %d, %s / %s', ply, self.num_gaussians, deg,
                 spec.type, spec.rasterize_mode)

    def changed_on_disk(self) -> bool:
        try:
            return self.ply.stat().st_mtime != self.mtime
        except FileNotFoundError:
            return False

    @property
    def num_gaussians(self) -> int:
        return int(self.a['means'].shape[0])

    def bounds(self):
        """(center, size): robust to floaters (5th..95th percentile of the centers)."""
        m = self.a['means'].cpu().numpy()
        if len(m) == 0:
            return np.zeros(3), 1.0
        lo, hi = np.percentile(m, 5, axis=0), np.percentile(m, 95, axis=0)
        return (lo + hi) / 2, float(max(np.linalg.norm(hi - lo), 0.5))

    def render(self, T_world_cam: np.ndarray, fov_y: float, width: int, height: int,
               mode: str = 'RGB', min_opacity: float = 0.0) -> np.ndarray:
        """uint8 (height, width, 3). T_world_cam: OpenCV camera (x right, y down, z forward)."""
        torch = self.torch
        with self.lock:
            a, deg, render_fn = self.a, self.sh_degree, self.render_fn
        if min_opacity > 0:
            keep = a['opacities'] >= min_opacity
            a = {k: v[keep] for k, v in a.items()}
        if a['means'].shape[0] == 0:
            return np.zeros((height, width, 3), np.uint8)
        viewmat = torch.as_tensor(np.linalg.inv(T_world_cam), dtype=torch.float32, device=self.device)
        K = torch.as_tensor(pinhole_K(fov_y, width, height), dtype=torch.float32, device=self.device)
        with torch.no_grad():
            out, alpha, _ = render_fn(
                means=a['means'], quats=a['quats'], scales=a['scales'], opacities=a['opacities'],
                colors=a['colors'], viewmats=viewmat[None], Ks=K[None], width=width, height=height,
                sh_degree=deg, render_mode='RGB+ED' if mode == 'Depth' else 'RGB')
        if mode == 'RGB':
            img = out[0, ..., :3].clamp(0, 1).cpu().numpy()
            return (img * 255).round().astype(np.uint8)
        acc = alpha[0, ..., 0].clamp(0, 1).cpu().numpy()
        if mode == 'Opacity':
            return np.repeat((acc * 255).round().astype(np.uint8)[..., None], 3, axis=2)
        if mode != 'Depth':
            raise ValueError(f'unknown mode {mode!r}; one of {MODES}')
        from gs_explore.core.runpkg import _cv2

        depth = out[0, ..., 3].cpu().numpy()
        valid = (acc > 0.5) & np.isfinite(depth) & (depth > 0)
        u8 = np.zeros(depth.shape, np.uint8)
        if valid.any():
            lo, hi = np.percentile(depth[valid], [2, 98])
            u8[valid] = (np.clip((depth[valid] - lo) / max(hi - lo, 1e-6), 0, 1) * 255).astype(np.uint8)
        cv2 = _cv2()
        img = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)[:, :, ::-1].copy()   # near blue, far red
        img[~valid] = 0
        return img


def serve(ply, host: str = '0.0.0.0', port: int = 8080, device: str = 'cuda:0',
          max_side: int = 960, watch: bool = False, render_fn=None,
          stop: Optional[threading.Event] = None) -> None:
    import viser

    view = SplatView(resolve_ply(ply), device, render_fn)
    server = viser.ViserServer(host=host, port=port, verbose=False)
    server.scene.set_up_direction('+z')          # GLIM's glim_map is z-up
    gui_mode = server.gui.add_dropdown('Mode', MODES, initial_value='RGB')
    gui_res = server.gui.add_slider('Max resolution', min=160, max=1920, step=32,
                                    initial_value=max_side)
    gui_opa = server.gui.add_slider('Min opacity', min=0.0, max=0.95, step=0.05, initial_value=0.0)
    gui_reset = server.gui.add_button('Reset view')
    n_cams = max(len(view.cameras), 1)
    gui_kf = server.gui.add_slider('Keyframe', min=0, max=n_cams - 1, step=1, initial_value=n_cams - 1,
                                   disabled=not view.cameras)
    gui_go = server.gui.add_button('Go to keyframe', disabled=not view.cameras)
    gui_info = server.gui.add_markdown('')

    clients = {}           # client_id -> {'client', 'moved_at', 'dirty', 'full'}
    lock = threading.Lock()

    def mark_all(*_):
        with lock:
            for st in clients.values():
                st['dirty'] = True

    for g in (gui_mode, gui_res, gui_opa):
        g.on_update(mark_all)

    def home(client) -> None:
        center, size = view.bounds()
        client.camera.position = center + np.array([-0.6, -0.6, 0.45]) * size
        client.camera.look_at = center

    def on_connect(client) -> None:
        # Start where the rover's camera was: the overview (Reset view) is far outside the
        # training views, where any splat breaks up into needles and blobs.
        if view.cameras:
            go_to_keyframe(client)
        else:
            home(client)
        with lock:
            clients[client.client_id] = {'client': client, 'moved_at': time.monotonic(),
                                         'dirty': True, 'full': False}

        @client.camera.on_update
        def _(_cam):
            with lock:
                st = clients.get(client.client_id)
                if st:
                    st.update(dirty=True, moved_at=time.monotonic())

    def on_disconnect(client) -> None:
        with lock:
            clients.pop(client.client_id, None)

    server.on_client_connect(on_connect)
    server.on_client_disconnect(on_disconnect)

    @gui_reset.on_click
    def _(event):
        if event.client is not None:
            home(event.client)

    def go_to_keyframe(client) -> None:
        cams = view.cameras
        if not cams:
            return
        c = cams[min(int(gui_kf.value), len(cams) - 1)]
        with client.atomic():
            client.camera.fov = c['fov_y']
            client.camera.wxyz = matrix_to_quat_wxyz(c['T'][:3, :3])
            client.camera.position = c['T'][:3, 3]

    @gui_go.on_click
    def _(event):
        if event.client is not None:
            go_to_keyframe(event.client)

    @gui_kf.on_update
    def _(event):
        if event.client is not None:
            go_to_keyframe(event.client)

    def refresh_keyframe_gui() -> None:
        n = len(view.cameras)
        gui_kf.disabled = gui_go.disabled = n == 0
        if n:
            gui_kf.max = n - 1

    last_ms, last_size, last_info, last_check = 0.0, (0, 0), 0.0, 0.0
    log.info('viewer at http://%s:%d  (Ctrl+C to quit)', 'localhost' if host == '0.0.0.0' else host, port)
    stop = stop or threading.Event()
    try:
        while not stop.is_set():
            now = time.monotonic()
            if watch and now - last_check > 2.0:
                last_check = now
                if view.changed_on_disk():
                    time.sleep(0.5)                 # let the writer finish (it renames into place)
                    view.load(view.ply)
                    refresh_keyframe_gui()
                    mark_all()
            if now - last_info > 1.0:
                last_info = now
                gui_info.content = (f'**{view.num_gaussians:,} Gaussians**, SH degree {view.sh_degree}, '
                                    f'{len(view.cameras)} keyframes  \n'
                                    f'{view.spec.type.upper()}, {view.spec.rasterize_mode}  \n'
                                    f'`{view.ply.name}`  \nlast frame {last_size[0]}x{last_size[1]} '
                                    f'in {last_ms:.0f} ms' + ('  \nwatching for changes' if watch else ''))
            with lock:
                work = []
                for st in clients.values():
                    if st['dirty']:
                        work.append((st, PREVIEW_SCALE))
                    elif not st['full'] and now - st['moved_at'] > SETTLE_S:
                        work.append((st, 1.0))
                    else:
                        continue
                    st['dirty'], st['full'] = False, work[-1][1] == 1.0
            if not work:
                time.sleep(0.01)
                continue
            for st, scale in work:
                cam = st['client'].camera
                try:
                    T = np.eye(4)
                    T[:3, :3], T[:3, 3] = quat_wxyz_to_matrix(cam.wxyz), cam.position
                    w, h = image_size(cam.aspect if cam.image_height else 0.0,
                                      max(64, int(gui_res.value * scale)))
                    t = time.monotonic()
                    img = view.render(T, cam.fov, w, h, gui_mode.value, gui_opa.value)
                    last_ms, last_size = (time.monotonic() - t) * 1000, (w, h)
                    st['client'].scene.set_background_image(img, format='jpeg', jpeg_quality=85)
                except Exception:  # noqa: BLE001 - one bad frame (client gone mid-render) isn't fatal
                    log.debug('render failed', exc_info=True)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
