# gs_explore

Uncertainty-guided exploration with 3D Gaussian Splatting. Two halves, one codebase:

- **Onboard (Jetson):** `explorer_node` picks next-best-view goals for Nav2. Its uncertainty comes from a small, incremental gsplat splat with GauSS-MI-style reliability (`config/onboard.yaml`), or, as the no-GPU fallback, from per-voxel directional view counts (`config/onboard_proxy.yaml`).
- **Off-board (NRP), batch only:** after each run, Jobs turn the bag into a run package, train the high-quality splat, compute every reported metric, and measure how well the proxy matched GauSS-MI on that splat.

Design: [docs/3dgs_design.md](../../../docs/3dgs_design.md).

## What's in it

| Path | What | Needs |
|---|---|---|
| `gs_explore/core/` | Config schema, geometry, the shared keyframe rule, run-package format, occupancy grid, Gaussian model, training loop, GauSS-MI reliability, the view-count proxy, candidate viewpoints, metrics | NumPy (+ SciPy); PyTorch + gsplat for anything that renders |
| `gs_explore/online/` | The planning session (one stop-and-go cycle per call) with its two backends, and the transport interface (`ReplayTransport` for recorded runs) | `proxy`: NumPy only. `gaussmi`: GPU |
| `gs_explore/ros/` | `explorer_node` (the onboard ROS 2 node) and its ROS-free helpers | rclpy, tf2_ros, nav2_msgs |
| `gs_explore/offline/` | `export`, `align`, `retrain`, `proxy_eval`, the S3/directory store and the three NRP stages, `train_splat` | export/align/prep: no PyTorch, no GPU |
| `config/` | `onboard.yaml`, `onboard_proxy.yaml`, `offline.yaml` (the benchmark), `jetson.yaml`, `jetson_hq.yaml`, `jetson_best.yaml` (splats on the Jetson); loading is strict (unknown keys are errors) | |
| `gs_explore/viewer.py` | `view`: browse a splat in a web browser, rendered with gsplat on this machine | PyTorch + gsplat + viser |
| `test/` | 108 tests on a synthetic room and a synthetic rover bag | CPU only |

Commands (`gs-explore` after `pip install`, or `python -m gs_explore` anywhere):

```
export      sensor bag + GLIM dump -> run package          (any machine; no ROS needed)
align       ICP a run's map to the held-out session's map  (any machine)
prep        NRP stage 1: export + align from the store      (CPU Job)
retrain     NRP stage 2: fixed-budget retrain + evaluation  (GPU Job, one pod per seed)
proxy-eval  NRP stage 3: view-count proxy vs GauSS-MI      (GPU Job)
push        upload a bag / GLIM dump / run package to the store (S3)
train       build a splat from one run, resumable          (GPU; e.g. on the Jetson)
selftest    synthetic scene through gsplat + the trainer    (GPU; "does this device work?")
replay      run the onboard planner open-loop over a run    (GPU for gaussmi; CPU for proxy)
view        browse a splat .ply in a web browser            (GPU renders; any browser views)
export-ns   run package -> Nerfstudio dataset (splatfacto)  (any machine)
eval-splat  score any 3DGS .ply on the held-out keyframes   (GPU; e.g. splatfacto's)
eval-map    a splat as a map: photometric, depth + geometry vs the GLIM map, figures (GPU; headless)
map-ablation  flatten / prune / depth_sup arms: train + eval-map each, one table (GPU; batch Job)
```

The onboard node: `python -m gs_explore.ros.explorer_node --config <onboard*.yaml> [--out DIR] [--auto-start] [--shadow]` (or `ros2 run gs_explore explorer_node ...` after `scripts/build.sh offboard`).

Exit codes: 0 success (or already done), 1 error, 2 invalid config or arguments, 3 wall-clock limit hit.

## Live mapping while you drive (check the pipeline first)

On the Jetson **host** (dev container running, rover-splat image built):

```bash
scripts/teleop_3dgs.sh [--joy] [--record]
```

It starts the live mapper (`live_mapper_node`, the planner's own mapper with `onboard.yaml`) in the rover-splat image, then LiDAR + GLIM, the OAK-D and `keyframe_bridge` with keyboard teleop in the dev container. No planner, no goals. Watch in RViz (fixed frame `glim_map`):
- `/gs_explore/render` (Image): camera | splat render | GauSS-MI uncertainty (bright = not yet learned) at the newest keyframe
- `/gs_explore/gaussians` (PointCloud2): Gaussian centers in their colors
- `/gs_explore/status`: keyframes, Gaussians, loss, PSNR on the newest keyframe, and seeding counters: `seeded`, `masked_out` (already explained by the map), `pruned` (faint ones removed at the cap), `dropped_at_cap` (should stay 0; if it grows, the cap is too small)

The splat is saved to `/tmp/rover/live_map_<time>/map_latest.ply` every minute and `map_final.ply` when you quit; the mapper log is `/tmp/rover/live_mapper.log`.

## Looking at a splat

On the Jetson **host**:

```bash
scripts/view_splat.sh --latest                    # newest /tmp/rover/live_map_* (map_final.ply, else map_latest.ply)
scripts/view_splat.sh /tmp/rover/live_map_<time>  # or any .ply / splats/<run>/ inside the checkout
scripts/view_splat.sh --latest --watch            # during a live run: reloads map_latest.ply as it's rewritten
```

Then open `http://localhost:8080` on the Jetson, or `http://<jetson-ip>:8080` from a laptop. gsplat renders every frame on the Jetson's GPU (the same renderer the mapper trains with); the browser only shows the images, so it needs no GPU and no internet. Drag to orbit, scroll to zoom, right-drag to pan. The panel switches RGB / depth (near blue, far red) / opacity (white where the map has coverage), sets the resolution, and hides faint Gaussians ("Min opacity", for floaters). **Judge a map from "Go to keyframe" first** (it uses `cameras.json`, written next to every live map and `train` splat): a splat only has to look right near the camera poses it was trained on, and any splat breaks up when viewed from far outside them. Elsewhere: `pip install -e ".[view]"` and `python -m gs_explore view <ply>` on any CUDA machine. The `.ply` files are in the standard 3DGS layout, so other splat viewers open them too.

## Exploring with it (on the rover)

In the dev container:

```bash
scripts/nbv_explore.sh --proxy        # view-count planner, runs right there (no GPU)
scripts/nbv_explore.sh                # everything except the GauSS-MI planner, then on the HOST:
scripts/gs_mapper.sh                  #   the GauSS-MI planner in the rover-splat image
scripts/nbv_explore.sh --shadow [--proxy]   # frontier arm: frontier_explorer drives, planner only logs
ros2 topic pub --once /mission/control std_msgs/msg/String "data: start"
scripts/record.sh --benchmark --arm nbv     # in another shell (nbv_proxy / frontier / heldout)
```

The rover-splat image (`docker/Dockerfile.splat`) is NGC PyTorch + gsplat compiled for the Orin + a minimal ROS 2 Jazzy; build it once on the Jetson. The proxy planner needs the rover image rebuilt once for SciPy (`docker compose -f docker/compose.yaml build`).

**Which planner?** Try GauSS-MI first. Fall back to `--proxy` if, with the full stack running, it runs out of memory, cycles routinely take over ~30 s, or GLIM or Nav2 start missing their rates (design §4.5). Either way every decision, with every candidate's score (and the proxy's score, when GauSS-MI drives), goes into the bag on `/gs_explore/cycle`.

## After a run: the batch reconstruction on NRP

```bash
scripts/splat_from_bag.sh --glim-only bags/<bag>        # Jetson host: offline GLIM -> bags/<bag>_glim
scripts/nrp_batch.sh bags/<bag> --arm nbv --session <id> --heldout <heldout_run> --dry-run
scripts/nrp_batch.sh bags/<bag> --arm nbv --session <id> --heldout <heldout_run>
```

`nrp_batch.sh` uploads the bag and GLIM trajectory to S3, then runs the three stages as Jobs, waiting for each: **prep** (CPU: export + ICP alignment), **retrain** (GPU, one pod per seed), **proxy-eval** (GPU). Each pod pulls its inputs, works, pushes results and exits; no pod waits or sleeps, and each is capped at 1 h. Re-running after a failure redoes only what's missing. Results: `<store>/results/<run_id>/seed_<s>/metrics.json` and `.../proxy_eval/summary.json`. The held-out pass of a session only needs `--arm heldout` (prep only). Settings: `ros2_ws_offboard/deploy/nrp/nrp.env` (copy `nrp.env.example`).

Export refuses bags it can't use correctly, with a message saying why:
- **No camera_info / non-zero distortion:** the bag predates the OAK-D fix, or `rgb_undistort` was off.
- **Image size differs from camera_info:** depth isn't aligned to color.
- **No `/tf_static`:** recording started before the stack.

Without `start`/`end` on `/mission/control` (a teleop bag), the whole bag is the exploration window. Frames more than 0.15 s from a GLIM pose are dropped and counted in `manifest.yaml`.

The same steps run by hand on any machine, with paths instead of a store:

```bash
python -m gs_explore export --config config/offline.yaml --bag bags/<bag> --glim-dump bags/<bag>_glim \
    --runs-root runs --run-id <run> --arm teleop --session <date>
python -m gs_explore align --config config/offline.yaml --run runs/<run> --reference runs/<heldout>
python -m gs_explore retrain --config config/offline.yaml --run runs/<run> --heldout runs/<heldout> --out results/<run> --seed 0
python -m gs_explore proxy-eval --config config/onboard.yaml --run runs/<run> \
    --splat results/<run>/seed_0/point_cloud.ply --out results/<run>/proxy_eval
```

## Building a splat on the Jetson (offline)

The Orin Nano's GPU can also train a splat from a recorded bag, with the robot stack stopped. It's slow and not a benchmark, but needs no network:

```bash
docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/   # once; long compile
scripts/splat_from_bag.sh --selftest [--config .../onboard.yaml]       # does gsplat work here? how fast?
scripts/splat_from_bag.sh bags/<bag>                                    # GLIM -> export -> train
```

Outputs: `bags/<bag>_glim/`, `runs/<bag>/` and `splats/<bag>/` (`point_cloud.ply`, `model.json`, `cameras.json`, `renders/` with ground truth | render [| pose-refined + colour-corrected render] for held-back frames, `metrics.json`). Re-running skips finished steps and resumes training from its checkpoint. Config: `config/jetson.yaml` (640×360, SH degree 1, ≤ 400k Gaussians, 10k iterations; first guesses). For a sharper splat: `--config ros2_ws_offboard/src/gs_explore/config/jetson_hq.yaml --run-id <bag>_hq` (3–4x more training views, 30k iterations; roughly 3x longer, resumable).

**Held-out metrics** in `metrics.json`: `psnr_mean`/`ssim_mean` (raw, at the GLIM pose), `*_cc_mean` (after fitting a 3×3 + bias colour transform to each held-out image: exposure and white balance aren't the model's to predict), and with `eval.pose_refine_iters > 0` also `*_pr_mean` and `*_pr_cc_mean` (after test-time pose refinement). `headline` names the one to compare: pose-refined + colour-corrected when refinement is on.

### Splat-quality options (offline only, all off by default)

| Option | Config | Effect |
|---|---|---|
| Anti-aliased rasterization | `model.rasterize_mode: antialiased` | gsplat's 2D filter: fewer sub-pixel needles that alias away from the keyframes |
| Camera pose refinement | `train.pose_opt: true` | learns an SE(3) correction per training keyframe; `cameras.json` holds the corrected poses |
| Exposure / white balance | `train.appearance: affine` | learns a 3×3 + bias colour transform per training keyframe, used in the loss only |
| 2D Gaussian splatting | `model.type: 2dgs` | flat surfels with normal and distortion losses; needs `strategy.type: default` (MCMC is rejected) and can't be anti-aliased |

Settings follow gsplat v1.5.3's `simple_trainer.py` / `simple_trainer_2dgs.py`; details in design §6.4. A splat is always rendered with the rasterizer it was trained with: `model.json` next to the `.ply` says which, and the viewer, `train`, `retrain`, `eval-splat` and `proxy-eval` read it (no `model.json` = 3DGS, classic; `proxy-eval` refuses 2DGS). Online configs reject all four. `config/jetson_best.yaml` is `jetson_hq.yaml` with the options expected to win (3DGS + anti-aliasing + pose + exposure): **provisional until the ablation below has run**.

**Measuring them** (Jetson host, robot stack stopped; ~3–4 h unattended, re-runnable):

```bash
scripts/splat_ablation.sh                  # selftest per option, then 7 arms x 7000 iterations on
                                           # runs/rover_20261203_184208_hq -> splats/ablation_<run>/results.md
# edit config/jetson_best.yaml to the winner, then:
scripts/splat_ablation.sh --final          # jetson_best at 30k -> splats/<run>_best; baseline vs best -> final.md
```

Arms: baseline (`jetson_hq.yaml`), +anti-aliasing, +pose, +exposure, +2DGS, all 3DGS options, 2DGS + pose + exposure. Each arm is a config generated from `jetson_hq.yaml` (`splats/ablation_<run>/configs/`) with `eval.pose_refine_iters: 200` and its step schedules compressed to the shorter budget. The table has held-out PSNR/SSIM (raw, colour-corrected, pose-refined, both), training time, Gaussians, peak GPU memory (PyTorch) and peak system RAM (`tegrastats`).

### Map-quality options: flatten, prune, LiDAR depth (all off by default)

For floaters, needles along camera rays and doubled walls in the global map. Each is a config section; with all three off, training is unchanged (the loss is computed in the same order).

| Section | What it does |
|---|---|
| `flatten` (`enabled`, `weight` 100, `aniso_weight` 10, `aniso_ratio` 10) | `weight * mean(min axis scale, m)` pushes each Gaussian to a disc on the surface; `aniso_weight * mean(relu(max/mid - aniso_ratio))` penalizes needles. 3DGS only. With indoor seeds at 0.5–3 cm, the min-scale term starts at ~0.5–3 (5–10x the photometric loss) and fades as the axis flattens |
| `depth_sup` (`enabled`, `weight` 0.1, `point_size_m`, `max_splat_px`, `max_depth_m`) | L1 of rendered depth vs the run's `map.ply` (GLIM) projected into each keyframe with a z-buffer (`core/lidar.py`), LiDAR pixels only. Separate from `train.loss.lambda_depth` (OAK-D stereo depth). Offline only |
| `prune` (`enabled`, `every` 1000, `start_iter`, `stop_iter`, `min_opacity` 0.01, `min_views` 3, `visibility_min_weight` 0.1, `max_world_scale` 0.05, `max_aniso` 20, `lidar_floaters` false, `lidar_dist` 0.15, `opacity_reset_every` 3000) | Every `every` steps removes Gaussians that are faint, seen in fewer than `min_views` training views (a full visibility pass, `core/visibility.py`: summed blending weight >= `visibility_min_weight` in a view), longer than `max_world_scale` x scene scale, needle-shaped, or (opt.) farther than `lidar_dist` from the GLIM map. Opacity resets (to 2 x `min_opacity`) for MCMC / no strategy; `strategy: default` resets itself. Per-criterion counts: `prune_log.jsonl` and `metrics.json` `prune`. Offline only; `null` disables a criterion |

Every loss term's mean is logged per chunk (`loss_terms.jsonl` from `train`; `loss_*` columns in `retrain`'s `train_log.csv`).

**On the Jetson** (host, robot stack stopped; unattended, re-runnable):

```bash
scripts/map_ablation.sh --background       # check (tests + GPU selftest), eval-map of the existing
                                           # splats/<run>, then 5 arms x 7000 iterations (~3 h)
scripts/map_ablation.sh status             # progress; the table when it's there
scripts/map_ablation.sh eval <splat dir>   # eval-map of any splat trained on the same run + config
```

Defaults: `--run rover_20261203_184208_hq`, `--base config/jetson_hq.yaml`, `--iters 7000`. Results in `splats/map_ablation_<run>/`: `results.md` (the table), `baseline_full/` (the existing 30k splat, same metrics), `<arm>/eval/metrics.md` + `figures/`. Steps run alone too: `check`, `baseline`, `run`. Delete `check.ok` there to re-run the check after code changes.

The commands underneath (any GPU machine with the package):

```bash
python -m gs_explore eval-map --config <cfg> --run runs/<run> --splat splats/<run> --out splats/<run>/eval_map
#   [--lidar <glim_map.pcd|.ply>] [--no-lpips] [--no-figures]: metrics.json, metrics.md, figures/*.png
python -m gs_explore map-ablation --base <cfg> --run runs/<run> --out ablations/<run> [--iters 15000]
#   arms baseline flatten prune flatten_prune flatten_prune_depth -> ablations/<run>/results.md
```

On NRP (one GPU pod per arm; results under `ablation/<run>/` in the store, `results.md` is the table):

```bash
kubectl -n $NRP_NAMESPACE create configmap gs-mapabl-base --from-file=offline.yaml=<base cfg>
python3 deploy/nrp/render_job.py map-ablation --run-id <run> --offline-cm gs-mapabl-base \
    --onboard-cm <onboard cm> [--iters 15000] | kubectl -n $NRP_NAMESPACE apply -f -
```

Each pod must fit in the 1 h pod limit: keep the base config's `train.wall_clock_limit_s` around 2400 s or lower (training + the prune visibility passes), leaving room for eval-map. A limit hit pushes the checkpoint; delete and re-apply the Job to continue. `python -m gs_explore map-ablation ... --store <url> --table-only` rebuilds the table.

## A reference reconstructor: Nerfstudio splatfacto

Same data, same held-out keyframes, same renderer and metrics as `train`; only the training differs. So it answers whether our trainer or the capture limits quality, and for the benchmark it's a second reconstructor (every arm through the same one, same settings).

```bash
# 1. anywhere (no GPU): the dataset, with the config you compare against
python -m gs_explore export-ns --config config/jetson_hq.yaml --run runs/<run> --out ns/<run>
# 2. on a CUDA machine with nerfstudio 1.1.5 (not the Jetson): copy ns/<run> over, then
ns/<run>/run_splatfacto.sh            # ns-train splatfacto (30k) -> splatfacto/splat.ply
# 3. back here (GPU: the rover-splat image on the Jetson works): our metrics on the same frames
python -m gs_explore eval-splat --config config/jetson_hq.yaml --run runs/<run> --dataset ns/<run> \
    --splat ns/<run>/splatfacto/splat.ply --ns-transforms ns/<run>/splatfacto/dataparser_transforms.json \
    --out splats/<run>_splatfacto
```

Compare `splats/<run>_splatfacto/metrics.json` with `splats/<run>/metrics.json` from `train` with the same config (same `per_view` frames); `scripts/view_splat.sh splats/<run>_splatfacto` shows it in the world frame. Nerfstudio's own `ns-eval` numbers are written too (`splatfacto_ns_eval.json`) but use its renderer and background, so they aren't the comparison. The dataset must be trained with `--orientation-method none` (the script does): eval-splat undoes Nerfstudio's scale and translation, and refuses a rotated world.

## Tests

```bash
pip install -e ".[export,test]" torch --index-url https://download.pytorch.org/whl/cpu   # CPU torch is enough
python -m pytest test/
```

The tests never call gsplat: it needs CUDA, even on its PyTorch reference path. `test/conftest.py` provides a CPU stand-in renderer whose output, like gsplat's, is linear in per-Gaussian colors and differentiable, which is all the trainer, pose refinement and GauSS-MI math depend on. ROS isn't needed either: the node's logic that can be separated from rclpy lives in `ros/bridge.py` and is tested.

## Verified vs not yet

| | Status |
|---|---|
| Config, geometry, keyframe rule, run package, occupancy/path distances, export (synthetic rover bag, incl. decision log), ICP | Tested here (CPU) |
| View-count proxy: counting, direction channels, occlusion, scoring, done rule; proxy session needs no PyTorch | Tested here (CPU) |
| Trainer loop, appending Gaussians, checkpoint resume, determinism, retrain outputs/idempotency/timeout, replay with both backends | Tested here with the stand-in renderer |
| Splat-quality options: config rules (offline only; 2DGS needs DefaultStrategy, no anti-aliasing), `model.json` and rasterizer dispatch in train / eval-splat / viewer / proxy-eval, pose and colour corrections (identity at start, gradients, schedules, exact checkpoint resume, refined `cameras.json`), colour-corrected and pose-refined held-out metrics, 2DGS losses with their start steps, surfel orientation from depth | Tested here with the stand-in renderers (`fake_render`, `fake_render_2dgs`) |
| 2DGS with gsplat's own `DefaultStrategy` (densification on `gradient_2dgs`, the Gaussian cap) | Tested here on CPU when gsplat's Python code is installed (`pip install --no-deps` with `BUILD_NO_CUDA=1`); skipped otherwise |
| Map-quality options (flatten / prune / depth_sup), eval-map, map-ablation (local and store mode) | Config rules, LiDAR projection, PCD reading, geometry metrics and arm configs checked here with NumPy; the torch tests in `test/test_map_options.py` are **written but not yet run** (no PyTorch on the machine they were written on) |
| GauSS-MI update and information | Tested against a brute-force computation of the same formulas |
| NRP stages through a local store (prep, retrain, proxy-eval, idempotency); S3 store against a fake client | Tested here (CPU) |
| Job manifests and rule checks (`nrp_batch.sh --dry-run`, rejected bad manifests) | Checked here |
| `explorer_node` keyframe pairing, image decoding, stop-and-go gate | Tested here (ROS-free parts) |
| Viewer: loading, camera math, render modes; a headless browser connecting, orbiting and getting frames | Tested here with the stand-in renderer (one-off browser check, not in `test/`) |
| **`explorer_node` under ROS 2 Jazzy, Nav2 goals, TF** | **Not run yet** (needs the rover) |
| **Real gsplat rendering, densification, LPIPS, image quality, speed and memory on the Jetson** | **Not run yet: needs a CUDA GPU** |
| **The splat-quality options on the GPU** (`selftest` with each, the ablation, `jetson_best.yaml` at 30k) | **Not run yet**: `scripts/splat_ablation.sh` on the Jetson host |
| `Dockerfile.splat` (gsplat 1.5.3 + CUDA 13.2 + ROS on NGC), `Dockerfile.retrain` builds; real S3 | Not built / not run yet |
| Export on a real rover bag | **Step 2** |
| GauSS-MI ranking vs the authors' reference code | Not done (design §9) |
