# <div align="center">3DGS Mapper and Evaluation Design</div>

Status: **plan changed 2026-11-30: the planner runs on the Jetson, NRP is batch-only.** The `gs_explore` package is implemented and tested on CPU only; nothing has run on a GPU or on the rover yet (see the package [README](../ros2_ws_offboard/src/gs_explore/README.md) for what is and isn't verified). Scope: indoor room only.

One codebase serves two roles:

- **Onboard (Jetson Orin Nano), closed loop.** A small, incremental 3D Gaussian Splatting (3DGS) map: low resolution, a hard cap on Gaussians, keyframes only. Its one job is GauSS-MI uncertainty good enough to choose the next viewpoint; it doesn't need to look good. **Fallback** if the Jetson can't keep up: a cheap per-voxel view-count proxy drives exploration instead (§4.7).
- **Off-board (NRP), batch only.** After each run, Jobs take the run's bag, build the high-quality reconstruction, compute every reported metric, measure how well the proxy matched GauSS-MI on that reconstruction, and exit. Nothing streams into the cluster.

For the research question and the fair-comparison rules, see [CLAUDE.md](../CLAUDE.md).

## 1. Decisions

| Decision | Choice | Why |
|---|---|---|
| Mapper | Custom mapper on [gsplat](https://github.com/nerfstudio-project/gsplat) (Apache-2.0) | Takes external poses (no tracking to turn off), we own the per-step iteration budget, Gaussian parameters are plain tensors, and gsplat is actively maintained. MonoGS (Imperial non-commercial licence, no modification without permission) and SplaTAM (Inria non-commercial rasterizer, file-only input) were rejected. GauSS-MI is ROS 1 and built on MonoGS, so it serves as the **reference implementation** for the uncertainty score, not as code we run. |
| Uncertainty | GauSS-MI-style per-Gaussian probability plus mutual information (MI) per candidate view, reimplemented on gsplat | The method the proposal cites, and it scores candidate views without rendering ground truth. |
| Compute placement (2026-11-30) | **Planner onboard; NRP batch-only** | No lab GPU machine, no reply yet from NRP about streaming Jobs, and live DDS into the cluster would add latency and a Wi-Fi dependency to the control loop. Onboard planning keeps the loop on the rover; batch Jobs (pull from S3, work, push, exit) match NRP's "temporary pods, no sleep" rules exactly. |
| Fallback planner | Per-voxel directional **view counts** (§4.7), no GPU | If the onboard splat doesn't fit in memory or can't keep a cycle short, exploration still runs, and the proxy's agreement with GauSS-MI on the real splat is measured afterwards. That comparison is a valid result in itself. |
| Pose source | GLIM 6-DoF everywhere: live GLIM onboard, **offline GLIM re-run** for every reconstruction | Rule 1. Running offline GLIM on every arm's own bag makes the pose estimator identical across arms. |
| Middleware | Fast DDS (Jazzy default), unchanged | Already working. Images never leave the rover during a run. |
| Metrics | Computed **only** from the NRP batch reconstruction | Onboard compute limits can't affect the scores, and every arm is scored the same way. |
| Platform | Ubuntu 24.04 + ROS 2 Jazzy on the Jetson. NRP images need no ROS | The batch stages read a ROS-free "run package" (§6). |

## 2. Prerequisites in the onboard stack

| Item | Status |
|---|---|
| RGB-D registered pair: depth aligned to color on the device, `Sync` by device timestamp, capture-time stamps, `CameraInfo` from each frame's transformation, `16UC1` depth | **Done in `oakd_publisher` (2026-11-14), not yet run on hardware.** Verify with the checks in §2.1 |
| Exposure and white-balance lock (`rgb_exposure_us`, `rgb_white_balance_k`) | Parameters exist, default auto. Pick values per session (§7.2) |
| GLIM on live sensors indoors | **Passed** in manual teleop mapping (2026-11). Not yet used during autonomous exploration |
| `tree_bridge` (`map → glim_map`, §4.3), started by `glim.launch.py` | Implemented, not yet run on hardware |
| `keyframe_bridge` with GLIM poses and `/keyframe/camera_info` | Implemented, not yet run on hardware |
| Planner → Nav2 | `explorer_node` sends `NavigateToPose` itself (§4.2). The planned `goal_relay` isn't needed now that the planner is onboard; `exploration_msgs` stays in the tree but the planner doesn't use it |
| Benchmark recording profile (§5.1) | `scripts/record.sh --benchmark --arm <arm>` |

### 2.1 Hardware checks for the OAK-D change

1. The log shows `color intrinsics 1280x720 ...` and `depth (aligned) intrinsics 1280x720 ...` with identical numbers, and no "size differs" warning.
2. `ros2 topic hz` gives ~15 Hz on all four `/oakd/{color,depth}/{image_raw,camera_info}` topics. `ros2 topic echo --once /oakd/depth/image_raw --field encoding` prints `16UC1`.
3. **Alignment overlay:** save one color and one depth frame, colorize the depth, and blend them 50/50. Edges (door frames, table legs) must line up across the whole image, corners included. A mismatch only near the corners means the color undistortion and the reported `K` disagree. Then compare against `rgb_undistort:=false`, where `CameraInfo` carries the distortion model instead.
4. **Stamp check:** rotate the rover in place and watch RViz with fixed frame `map`. The depth point cloud (through `depth_image_proc`) should stay put on the walls, not swing with the turn.
5. Does the IR dot pattern appear in the color image with `ir_dot_projector_ma > 0`? If it doesn't, turn the projector on for runs (better depth on blank walls). If it does, leave it off.

## 3. Module layout

```
ros2_ws/src/keyframe_bridge/             # GLIM-posed RGB-D keyframes (onboard)
ros2_ws/src/robot_slam/.../tree_bridge   # map -> glim_map (onboard, glim.launch.py)

ros2_ws_offboard/                        # name kept; the package now runs on both sides
  src/gs_explore/                        # ament_python package, also pip-installable (NRP image)
    gs_explore/
      core/                              # no ROS, no networking
        config.py                        # strict schema, ${ENV} expansion, validation, sha256
        geometry.py                      # poses, quaternions, SLERP interpolation, TUM I/O, back-projection
        runpkg.py                        # run-package reader/writer (the export -> batch interface)
        keyframes.py                     # the ONE keyframe rule (all arms, onboard and offline)
        occupancy.py                     # 2D grid from depth, inflation, path distances
        gaussians.py                     # parameters, RGB-D init, appending, 3DGS-format PLY
        render.py                        # the injectable render function (gsplat by default); model.json (§6.4)
        trainer.py                       # Trainer.step(n): the ONE training loop; checkpoints
        uncertainty.py                   # GauSS-MI reliability update + view information (§4.6)
        proxy.py                         # view-count proxy: no torch, no GPU (§4.7)
        viewpoints.py                    # candidates on the grid, camera poses, scores
        metrics.py                       # PSNR / SSIM / LPIPS, observed coverage, completeness
        determinism.py, selftest.py      # seeding; synthetic GPU check
      online/
        session.py                       # PlanningSession + the two backends (splat+GauSS-MI | proxy)
        transport.py                     # Transport interface; ReplayTransport (recorded runs)
      ros/
        bridge.py                        # ROS-free: image decoding, keyframe pairing, cycle gate
        explorer_node.py                 # the onboard node: RosTransport, Nav2 goals (rclpy)
      offline/
        bagio.py                         # ROS-free bag reading (rosbags)
        export.py                        # sensor bag + GLIM dump -> run package   (no GPU, no torch)
        align.py                         # point-to-plane ICP to the held-out map    (no GPU, no torch)
        retrain.py                       # run package -> model + metrics
        proxy_eval.py                    # proxy vs GauSS-MI on the finished splat (§4.7)
        store.py, batch.py               # S3 / directory store; the three NRP stages (§6.2)
        train_splat.py                   # a splat on the Jetson from a bag (not a benchmark); held-out scoring
      cli.py                             # python -m gs_explore export|align|prep|retrain|proxy-eval|push|train|selftest|replay
    config/{onboard,onboard_proxy,offline,jetson,jetson_hq,jetson_best}.yaml
    test/                                # CPU tests: synthetic room + synthetic rover bag
  docker/Dockerfile.retrain              # NRP batch image: PyTorch + gsplat (compiled) + gs_explore[offline]; no ROS
  deploy/nrp/                            # render_job.py (Job manifests + rule checks), nrp.env settings
docker/Dockerfile.splat                  # Jetson: NGC PyTorch + gsplat (sm_87) + minimal ROS 2 Jazzy
```

**Rule:** `core/` is the only place the model, the losses and the keyframe rule live. The onboard planner and the batch reconstruction both call `Trainer.step(n)`; only the YAML differs. Nothing in `core/` knows which arm produced the data.

## 4. Onboard planner (closed loop)

### 4.1 Data flow (all on the Jetson)

```
oakd_publisher ─┐
GLIM ───────────┼─> keyframe_bridge ──/keyframe/{color,depth,pose,camera_info}──> explorer_node
tree_bridge ────┘    (GLIM 6-DoF pose, frame glim_map)                             │ PlanningSession
                                                                                    │  gaussmi: Trainer.step + GauSS-MI
/mission/control ("start"/"end") ─────────────────────────────────────────────────>│  proxy:   view counts (no GPU)
                                                                                    │
Nav2 (RPP, Ackermann) <──── NavigateToPose (goal in map, via TF map -> glim_map) ───┘
                                     /gs_explore/cycle: JSON Decision per cycle ──> sensor bag
```

Where it runs: the proxy planner needs only NumPy/SciPy, so it runs inside the dev container next to the stack (`scripts/nbv_explore.sh --proxy`). The GauSS-MI planner needs PyTorch and gsplat, which live in the `rover-splat` image (NGC PyTorch + gsplat for sm_87 + a minimal ROS 2 Jazzy). It joins the same ROS graph through host networking and shared `/dev/shm` (`scripts/gs_mapper.sh` on the host, while `scripts/nbv_explore.sh` runs the rest).

### 4.2 Node interface

`gs_explore.ros.explorer_node` (`python -m gs_explore.ros.explorer_node --config <cfg> [--out DIR] [--auto-start] [--shadow]`). Topics and frames come from the config's `ros:` section.

- **In:** `/keyframe/{color,depth,camera_info,pose}`, paired by their shared capture stamp; TF (`glim_map → base_link` for the robot pose, `base_link → oakd_camera_optical_frame` for the mount, `map → glim_map` for goals); `/mission/control` (`start`, `end`), like `frontier_explorer`.
- **Out:** `NavigateToPose` goals in `map`; `/exploration/viewpoint_goal` (`PoseStamped`, for RViz and the bag); `/gs_explore/cycle` (`std_msgs/String`, one JSON `Decision` per cycle with every candidate and its scores); `/mission/state`.
- **Stop-and-go:** a cycle runs at start, then each time Nav2 finishes the previous goal (arrived, failed, canceled) plus `online.settle_s`, so the last keyframes of the drive (GLIM-posed with a delay) are in. Goals that take longer than `online.goal_timeout_s` are canceled.
- **End:** `end` on `/mission/control`, the termination rule, the time budget, or `online.max_idle_cycles` cycles in a row without a reachable candidate. When the planner ends the mission itself it publishes `end`, which marks the end in the bag.
- **Failure:** if the node crashes, Nav2 finishes or cancels the current goal and the rover stops. Localization and control never depend on the planner.
- **Shadow mode** (`--shadow` or `planner.publish_goals: false`): the frontier arm. `frontier_explorer` drives; the planner scores and logs every `online.shadow_period_s`, so the log shows what it would have chosen.

### 4.3 Pose frames

The planning map and the candidate poses live in GLIM's frame, but Nav2 navigates in slam_toolbox's `map`. The onboard `tree_bridge` node publishes a TF edge `map → glim_map`. It takes the two pose estimates of the robot at the same timestamp, `T_map_base(t)` from the robot tree and `T_glimmap_base(t)` from GLIM's tree (through `glim_lidar` and the URDF's `base_link → livox_frame`), and computes `T_map_glimmap = T_map_base · T_glimmap_base⁻¹`. The result is low-pass filtered (the two SLAM systems drift differently) and published at 10 Hz.

`glim_map` has no parent otherwise, so this joins the two trees without giving `odom` or `base_link` a second parent. `keyframe_bridge` computes the camera pose as `T_glimmap_cam = T_glimmap_lidar(t) · T_lidar_cam`, with `T_lidar_cam` from `/tf_static`: `livox_frame → base_link → oakd_link → oakd_camera_optical_frame`.

### 4.4 Planning cycle

Implemented as `online/session.py` (`PlanningSession.run_cycle`):

1. The transport hands over every keyframe since the last cycle and the robot pose. Frames that pass the shared keyframe rule are downscaled to `camera.image_downscale` and their depth is folded into the 2D occupancy grid.
2. The **uncertainty backend** takes the new keyframes:
   - `gaussmi`: seed Gaussians from their depth (capped at `model.max_gaussians`), `Trainer.step(train.iters_per_cycle)` under `train.cycle_time_limit_s` (cut short and logged if it runs over), then a GauSS-MI reliability update per new keyframe (§4.6).
   - `proxy`: add the keyframes' directional view counts (§4.7).
3. **Termination:** stop when the smoothed share of reliable elements (Gaussians or voxels) passes `uncertainty.done_fraction`, at `mission.time_budget_s`, or at `mission.max_cycles`.
4. **Candidates:** traversable cells of the grid (known free, farther than `planner.footprint_inflation_m` from obstacles, reachable by an 8-connected path) on a `planner.candidate_spacing_m` lattice, `planner.headings` yaws each. Candidates within `planner.min_goal_separation_m` of the robot or of earlier goals are dropped; at most `planner.max_candidates` are kept (seeded sample). The OAK-D's height and tilt are fixed, so candidates are planar: camera pose = planar base pose · `T_base_cam`.
5. **Score:** `info_weight · I − distance_weight · path_length`, where `I` is the backend's per-pixel mean information rendered at 1/`uncertainty.render_downscale` of the working resolution. With `uncertainty.log_proxy: true` (default in `onboard.yaml`), the GauSS-MI planner also scores every candidate with the proxy, so each recorded decision carries both scores.
6. Return a `Decision` (goal, score, runner-up, every candidate with its info, score and proxy info, timings); the transport sends the goal and publishes the decision.

### 4.5 Jetson budget

The splat only has to rank candidate views, so `onboard.yaml` trades quality for speed and memory. These are first guesses, to be tuned from the self-test and a replay:

| Setting | `onboard.yaml` | (benchmark `offline.yaml`) |
|---|---|---|
| Training resolution | 320×180 (`image_downscale: 4`) | full |
| Gaussians | ≤ 150k (MCMC `cap_max`), SH degree 0 | MCMC cap, SH 3 |
| Training per cycle | 300 iterations, ≤ 20 s | 30k iterations total |
| Candidate rendering | 160×90, ≤ 120 candidates | — |
| Keyframe window | newest 10 + 50% random | all keyframes |

Memory is the binding constraint: the 8 GB is shared by CPU and GPU, GLIM alone peaked at 3.1 GB on the demo bag, and slam_toolbox, Nav2 and the CUDA context come on top. **Switch to the proxy (`--proxy`)** if, with the full stack running, any of these holds: the GauSS-MI planner runs out of memory or the system starts swapping; a cycle routinely takes longer than ~30 s; or GLIM or Nav2 starts missing their rates while the planner trains.

### 4.6 GauSS-MI implementation

GauSS-MI (Xie et al., RSS 2025), reimplemented from the paper on gsplat; no code from the GPL-3.0 reference implementation is used. Values the paper leaves open follow the authors' released config (`uncertainty:` in `onboard.yaml`):

- Loss image `L = 0.95 · mean_rgb|C − Ĉ| + 0.05 · |D − D̂|` (L1), floored at `min_loss` after scaling by `λ_L = 1.7`; log-odds and updates clipped to ±10; `λ_T = 10` (the paper's table says 7).
- Four directional reliability channels (+x, +y, −x, −y in the world frame), weighted by the camera-to-Gaussian direction, as in the authors' code.
- Both operations use stock gsplat rendering. **Information:** render each Gaussian's `−log P` as a one-channel color; each pixel then holds Σᵢ wᵢⱼ fᵢ exactly. **Update:** render a zero-valued differentiable per-Gaussian channel and back-propagate the per-pixel log-loss; the gradient each Gaussian receives is exactly Σⱼ wᵢⱼ L′ⱼ.
- Reliability is stored as a frozen entry in the parameter dict, so gsplat's densification (split, duplicate, relocate) carries it along with the Gaussians.

Deviations from the reference code, deliberate:
- No `T > 0.8` gate: every Gaussian is weighted by its blending weight αT (the paper's Eq. 10). "Touched" is the summed blending weight (`touch_min_weight`), not a hit count.
- No luminance sensor model `P(z|M)` (Eq. 18): the paper doesn't specify it and the released code doesn't implement it.
- Score `w_I · I − w_J · path_length` (the paper's Eq. 23, with path length as motion cost) instead of the code's previous-viewpoint penalty; repeats are prevented by `min_goal_separation_m`.

Still to do: compare our candidate ranking against the reference code on its example data (§9).

### 4.7 The view-count proxy, and how it's evaluated

**Proxy** (`core/proxy.py`, NumPy only). Every keyframe's depth (every `proxy.depth_stride`-th pixel) is binned into voxels of `proxy.voxel_m`. Each voxel keeps view counts in GauSS-MI's four direction channels; a keyframe adds, once per voxel it hits, the mean directional coefficient of its rays there. Uncertainty per channel is `u = exp(−views / proxy.saturation_views)`, so "probability reliable" is `1 − u`. A candidate view's information is computed like GauSS-MI's: splat the voxels into a z-buffer at the candidate camera, let the nearest voxel at each pixel contribute `Σₖ coeffₖ(view) · uₖ`, and average over pixels (pixels showing no voxel contribute `proxy.unseen_pixel_value`, 0 by default, which like GauSS-MI scores only what's already mapped). The done rule is GauSS-MI's, on voxels. Only the uncertainty source differs from the GauSS-MI planner; keyframes, grid, candidates and scoring are shared, and `onboard_proxy.yaml` differs from `onboard.yaml` only in `uncertainty.method`.

**Evaluation** (`gs-explore proxy-eval`, NRP stage 3, any run of any arm). The reference is GauSS-MI computed on the **high-quality splat** from the batch retrain (seed 0): its geometry is the final map, and reliability is rebuilt by replaying the run's keyframes in order, so at each decision time it reflects only what the rover had seen by then. The proxy replays the same keyframes. Decision points are the planner's recorded decisions (with the exact candidate sets it scored) when the bag has them; otherwise one every 30 s with candidates generated the same way. At each, both score the same candidate views at the same resolution. Reported per decision and summarized:

| Measure | Meaning |
|---|---|
| Spearman ρ, Kendall τ | Rank agreement over the candidate set |
| Top-1 agreement, top-5 overlap | Would they pick the same view? |
| Regret | Share of the best GauSS-MI information lost by taking the proxy's pick |
| Element Spearman | Per Gaussian: GauSS-MI uncertainty (mean −log P) vs the proxy's uncertainty at its voxel |
| Recorded vs proxy | For GauSS-MI runs: the onboard splat's own scores vs the proxy (both logged live) |

Recorded candidates are in the live GLIM frame; the reconstruction is in the offline re-run's frame. Both start at the first scan's pose, so they agree up to the difference between the two GLIM runs' estimates (typically centimeters indoors). That's acceptable for ranking views; check it on the first real run.

## 5. Logging

Each run produces **one bag**, named `<date>_<arm>_<nn>` (`scripts/record.sh --benchmark --arm <arm>`), recorded on the Jetson's NVMe. It is the **only input** to the batch reconstruction.

### 5.1 Sensor bag

| Topic | Purpose |
|---|---|
| `/livox/lidar`, `/livox/imu` | Offline GLIM re-run → poses, path length, run map |
| `/oakd/color/image_raw`, `/oakd/depth/image_raw`, `/oakd/{color,depth}/camera_info` | Training frames (registered RGB-D) |
| `/tf_static` | `T_lidar_cam` and the URDF mount offsets |
| `/tf`, `/vesc_odom`, `/oakd/imu` | Debugging; the online-pose comparison |
| `/mission/control`, `/mission/state`, `/exploration/*`, `navigate_to_pose/_action/status` | Exploration start and end times, goal outcomes |
| `/gs_explore/cycle` | The planner's decision log (below) |

**Rate and size:** for benchmark sessions, launch the OAK-D at `fps:=5`. Raw 1280×720 bgr8 plus 16UC1 depth is 4.5 MB per pair, ≈ 23 MB/s, or about 14 GB per 10-minute run before MCAP zstd. That's within NVMe bandwidth. It is also what gets uploaded to S3 after the run (§6.2), so upload over a wired link where possible. Check frame counts after every run with `ros2 bag info`.

**Clock:** the Livox driver stamps packets with the host clock on arrival when PTP isn't set up ([`pub_handler.cpp`](../ros2_ws/src/livox_ros_driver2/src/comm/pub_handler.cpp)). The OAK-D stamps are host-synced capture times. LiDAR poses and images therefore share one clock, with a few ms of LiDAR network latency.

### 5.2 Decision log

`/gs_explore/cycle` carries one JSON `Decision` per cycle: method (`gaussmi` or `proxy`), keyframe and element counts, training iterations and loss, timings, the termination fraction, the goal, and every candidate as `[x, y, yaw, path_m, info, score, proxy_info]`. `export` copies it into the run package as `decisions.jsonl`. The planner also writes it and map snapshots (`map_cycleNNN.ply`, or `proxy_cycleNNN.npz`) to `/tmp/rover/planner_<time>/`.

## 6. Off-board batch reconstruction (NRP)

### 6.1 Pipeline

```
Jetson, after the run                         NRP S3 bucket                     NRP Jobs (pull, work, push, exit)
  bag ── GLIM re-run (offline) ─┐
                                ├─ upload ──> bags/<bag>/, bags/<bag>_glim/ ──> 1. prep        CPU  export + align
                                                runs/<run_id>/            <──┘
                                                                            ──> 2. retrain     GPU  splat + metrics, × seeds
                                                results/<run_id>/seed_<s>/ <──┘
                                                                            ──> 3. proxy-eval  GPU  proxy vs GauSS-MI
                                                results/<run_id>/proxy_eval/ <─┘
```

**GLIM first, on the Jetson.** `scripts/splat_from_bag.sh --glim-only bags/<bag>` runs `glim_rosbag` on the bag with the pinned offline GLIM config ([glim.md](glim.md) §4) in the rover image and writes `bags/<bag>_glim/traj_lidar.txt`. Only that file is uploaded.

**export** (inside stage 1, or by hand: `python -m gs_explore export --config offline.yaml --bag <bag> --glim-dump <dump> --runs-root <dir> --run-id <id> --arm <arm> --session <id>`) needs no ROS, GPU or PyTorch (`offline/export.py`):

1. Read `/tf_static` for `T_lidar_cam` and `T_base_cam`, and `camera_info` for the intrinsics. A bag with non-zero distortion, mismatched image sizes or no `/tf_static` is refused with the reason.
2. For each color/depth pair (identical capture stamps), interpolate GLIM's `T_world_lidar` at the stamp (linear translation, SLERP rotation) and compose with `T_lidar_cam`. Drop frames more than `export.max_pose_gap_s` from a trajectory sample, and frames outside the exploration window (`start` → `end` on `/mission/control`; the whole bag if absent).
3. Build `map.ply` from every `export.map_every_n_scans`-th LiDAR scan, posed by GLIM, voxel-downsampled.
4. Copy `/gs_explore/cycle` into `decisions.jsonl`.
5. Write the run package. Images stay lossless: color as PNG (`export.rgb_format`), depth as 16-bit PNG in mm.

**Run package (the bag → batch interface):**

```
<runs_root>/<run_id>/
  manifest.yaml        # schema_version, run_id, arm (frontier|nbv|nbv_proxy|frontier3d|heldout|teleop),
                       # session_id, exploration window, depth_scale, bag sha256, GLIM dump and
                       # config hashes, exporter version + git sha, export config sha256, counts
  intrinsics.yaml      # width, height, fx, fy, cx, cy (pinhole; images are undistorted)
  extrinsics.yaml      # T_base_cam, T_lidar_cam (from the bag's /tf_static)
  frames.csv           # idx, stamp_ns, rgb, depth, tx ty tz qx qy qz qw (T_world_cam, GLIM frame)
  rgb/000000.png ...   # BGR on disk, as the camera produced it
  depth/000000.png ... # uint16 millimeters
  trajectory.txt       # GLIM lidar trajectory inside the window (TUM) → path length
  map.ply              # GLIM-posed LiDAR map → alignment, coverage reference
  decisions.jsonl      # the onboard planner's decisions, if the bag has them
  alignment.yaml       # written by `align`: reference_run_id, T_ref_run, fitness, rmse_m
```

Export writes everything into `<run_id>.tmp/` and renames it at the end, so a crashed export never looks complete. The run package holds every frame; **keyframe selection runs inside the retrain** with the config's rule, so all arms get identical selection.

**align**: point-to-plane ICP of `map.ply` against the held-out session's map. The initial guess is identity, since every run uses the same start pose by rule 3. It fails loudly if fitness < `align.min_fitness` or RMSE > `align.max_rmse_m`.

**retrain** (`python -m gs_explore retrain --config offline.yaml (--run <dir> --heldout <dir> --out <dir> | --store <url> --run <id> --heldout <id>) (--seed <s> | --seed-from-env JOB_COMPLETION_INDEX)`):

1. Load and validate the config, then record its sha256. Seed everything (§6.3).
2. Select keyframes (`keyframes.*`), initialize Gaussians from their depth, and run exactly `train.iters` iterations. No early stopping.
3. Save `point_cloud.ply`.
4. Evaluate. For each held-out view: map its pose into the run's frame through `alignment.yaml`, refine the pose for `eval.pose_refine_iters` with the Gaussians frozen (the same for every arm), render, then compute PSNR, SSIM and LPIPS.
5. Compute coverage (§7.3), path length and exploration time.
6. Write the results, then the `DONE` marker last, and exit 0. Any failure exits non-zero and writes no `DONE`.

**Results layout** (in the store):

```
results/<run_id>/seed_<s>/
  config.resolved.yaml   config_sha256.txt   env.json   # git sha, torch/gsplat/CUDA versions, GPU name
  point_cloud.ply
  metrics.json           # psnr/ssim/lpips mean+std, coverage, path_length_m, exploration_time_s, iters, train_time_s
  per_view.csv   train_log.csv   coverage_curve.csv
  DONE
results/<run_id>/proxy_eval/
  summary.json   per_decision.csv   per_candidate.csv   DONE
```

### 6.2 NRP Jobs

**Project rules for NRP.** These are the conditions of our A100 access, and they bind every manifest, script and person using the namespace:

1. **No `sleep`, ever.** Not in the container command, not in a wrapper script, not to "keep a pod up for debugging".
2. **Temporary pods only.** Every pod comes from a Job, does its work and exits. No interactive pods, no Deployments, no `kubectl exec` sessions into running work, no pod waiting for data or input.
3. **One hour per pod at most.** Every pod has `activeDeadlineSeconds: 3600`. Work that can't finish in an hour is split into stages, each a separate Job. Never raise the deadline.
4. **Clean up.** `ttlSecondsAfterFinished` deletes finished Jobs and pods. Data lives in S3, not in pods.
5. **Debug locally, not on NRP.** Code is tested on CPU first (the package's test suite). GPU checks run as short, self-terminating Jobs, never interactive pods.

**Why S3.** A pod can't wait for an upload (rules 1–2), and a PVC can only be filled from a pod. NRP's S3 can be written from the Jetson directly, so data goes up first and each pod pulls what it needs into scratch (`emptyDir`), works, pushes results, and exits. The batch image needs no ROS.

**Stages** (`offline/batch.py`; manifests from `deploy/nrp/render_job.py`):

| Stage | Job | Pod | Reads | Writes |
|---|---|---|---|---|
| 1. `prep` | 1 pod, CPU only | export (+ ICP to the held-out run) | `bags/<bag>`, `bags/<bag>_glim`, `runs/<heldout>` | `runs/<run_id>/` (manifest last, alignment after it) |
| 2. `retrain` | Indexed, one pod per seed, 1 GPU | `retrain` with `offline.yaml` | `runs/<run_id>`, `runs/<heldout>` | `results/<run_id>/seed_<s>/` (DONE last) |
| 3. `proxy-eval` | 1 pod, 1 GPU | `proxy-eval` with the onboard config | `runs/<run_id>`, `results/<run_id>/seed_0` | `results/<run_id>/proxy_eval/` |

Every stage checks its completion marker in the store first and exits 0 if it's there, so re-submitting after a failure redoes only what's missing. The held-out pass of a session only needs stage 1.

**One settings file, one command.** All NRP settings live in `ros2_ws_offboard/deploy/nrp/nrp.env` (copy `nrp.env.example`; git-ignored): namespace, kube context, image, S3 bucket and endpoints, the Secret holding the S3 keys, GPU resource and product, CPU and memory, seeds, Job deadline, both config paths. Then, after a run:

```bash
scripts/splat_from_bag.sh --glim-only bags/<bag>                     # Jetson host: GLIM poses
scripts/nrp_batch.sh bags/<bag> --arm nbv --session <id> --heldout <heldout_run> --dry-run
scripts/nrp_batch.sh bags/<bag> --arm nbv --session <id> --heldout <heldout_run>
scripts/nrp_batch.sh bags/<bag> ... --upload-only     # on the Jetson; then --skip-upload where kubectl is
```

The script uploads the bag and GLIM trajectory, creates the two configs as ConfigMaps named after their sha256 (so editing a config never changes a running Job), renders each stage's manifest to `/tmp/rover/nrp/`, **refuses to submit** anything that breaks the rules (a Job, `restartPolicy: Never`, pod deadline ≤ 3600 s, no `sleep`, no stdin/tty, at most 1 GPU, limits within 20% of requests), submits it, and waits with `kubectl wait` (on your machine, not in a pod) before the next stage.

- **Two timeouts in stage 2:** the pod deadline (1 h) and `train.wall_clock_limit_s` (45 min, leaving ~15 min for download, evaluation and upload). Hitting either is a **failure**, never a quietly shorter run.
- **Resources:** 1 GPU per pod; on NRP, A100s are the special resource `nvidia.com/a100` gated by a namespace quota. CPU and memory limits equal requests. NRP flags GPUs used below 40%, so frames are decoded once into memory to keep data loading ahead of training.
- **Same GPU product for every benchmark retrain:** pin one via `NRP_GPU_PRODUCT`; it is recorded in `env.json`.
- **Retrain time on an A100 is unmeasured.** The first pilot sets `train.iters` so training fits 45 min with margin.

### 6.3 Determinism

- Seed Python, NumPy and torch (CPU and CUDA). Set `torch.use_deterministic_algorithms(True, warn_only=True)` and `CUBLAS_WORKSPACE_CONFIG=:4096:8`. Shuffle data with a seeded `torch.Generator`. Train for a fixed iteration count, not a wall-clock budget.
- **Bit-exact reruns are not expected.** CUDA splatting rasterizers usually accumulate gradients with floating-point atomics, so the same seed may produce slightly different results; this is unconfirmed for gsplat and will be measured. The protocol: **3 training seeds per run**, report mean ± std, and measure the noise floor once by training the same run with the same seed twice. A difference between arms smaller than that noise floor doesn't count as a result.
- The analysis refuses to compare results whose `config_sha256` differ.
- The onboard planner is not deterministic (`deterministic: false` for speed); nothing reported comes from it directly.

### 6.4 Splat-quality options (offline only, default off)

Four options of the one training loop, for sharper offline splats. Each defaults to off, so `onboard*.yaml`, `offline.yaml` and every existing result behave as before; online mode rejects all four, because GauSS-MI, the planner and the live mapper are 3DGS with fixed keyframe poses and raw colours. They follow gsplat v1.5.3's reference trainers (`examples/simple_trainer.py`, `examples/simple_trainer_2dgs.py`, `examples/lib_bilagrid.py`).

| Option | What it does | Reference settings |
|---|---|---|
| `model.rasterize_mode: antialiased` | gsplat's 2D low-pass filter with opacity compensation (Mip-Splatting); no sub-pixel needles that alias away from the keyframes | `rasterization(rasterize_mode=...)`; works packed and unpacked |
| `train.pose_opt` | a learnable SE(3) correction per training keyframe: 9 numbers (translation + 6D rotation), zero at the start, right-multiplied onto camera-to-world | `CameraOptModule`; Adam lr `pose_opt_lr` 1e-5 decayed to 0.01×, weight decay `pose_opt_reg` 1e-6 |
| `train.appearance: affine` | a learnable 3×3 + bias colour transform per training keyframe, applied to the render in the loss only (exposure, white balance); an L2 term (`appearance_reg`, 0.01) pulls it to identity | the bilateral grid with a 1×1×1 grid, which is exactly this transform: Adam lr 2e-3 (eps 1e-15), linear warm-up from 0.01× over 1000 steps, then decay to 0.01× |
| `model.type: 2dgs` | flat surfels via `rasterization_2dgs`, with normal consistency (rendered normal vs normal of the rendered depth, `lambda_normal` 0.05 from step 7000) and depth distortion (`lambda_dist` 0.01 from step 3000) | `simple_trainer_2dgs.py`, `DefaultStrategy(key_for_gradient="gradient_2dgs")` |

Notes on 2DGS. MCMC is rejected: its relocation and noise injection use the 3D covariance, and no gsplat example pairs it with 2DGS. `DefaultStrategy` has no cap, so after each densification step the faintest Gaussians above `model.max_gaussians` are removed (memory stays bounded on the Jetson). Seeded surfels start on the observed surface (normal from the depth map; facing the camera where depth is missing) instead of the example's random rotations, which matters for a floor seen at grazing angles. `max_anisotropy` acts on the two in-plane axes. Anti-aliasing is 3DGS-only (`rasterization_2dgs` has no `rasterize_mode`; the example asserts it off).

**`model.json`.** A splat needs the rasterizer it was trained with, so `train`, `retrain` and `eval-splat` write `model.json` (`type`, `rasterize_mode`, `sh_degree`) next to `point_cloud.ply`, and everything that renders a splat reads it: the viewer, `train`'s evaluation, `retrain`, `eval-splat`, `proxy-eval`. A PLY without one (live maps, splatfacto, older splats) is 3DGS, classic. `proxy-eval` refuses a 2DGS splat. The PLY itself stays in the standard 3DGS layout.

**Held-out scoring.** Held-out views never get a learned correction. `train` and `eval-splat` report each held-out metric four ways: raw at the GLIM pose; colour-corrected (a 3×3 + bias transform fitted to each held-out image by least squares on unclipped pixels, `metrics.fit_affine_color`, after gsplat's `color_correct`); after test-time pose refinement (`retrain.refine_pose`, `eval.pose_refine_iters`); and both. **The headline is pose-refined + colour-corrected** (`metrics.json: headline`), applied identically to every splat, with or without the options: no model can predict an unseen frame's exposure and white balance (they drift with auto-exposure, as in teleop bags; benchmark sessions lock them, §7.2), and the benchmark already refines held-out poses. The raw numbers stay in the file. `retrain` adds the colour-corrected metrics only when `train.appearance` is on, so `offline.yaml`'s `metrics.json` is unchanged.

**Measuring them.** `scripts/splat_ablation.sh` (Jetson host) trains one arm per option and the combinations on one run package at a short budget, with every step schedule compressed by the same factor (as gsplat's `--steps_scaler`), and writes a table; `--final` trains `jetson_best.yaml` at the full budget and scores the existing `jetson_hq` splat on the same frames.

## 7. Evaluation protocol

### 7.1 Session structure

One session is one block of time with unchanged lighting and furniture and no people in the room:

1. Warm up the camera, then lock exposure and white balance (§7.2).
2. **Held-out pass:** teleop a slow loop of the room, covering places neither policy is guaranteed to visit. Recorded with the same bag profile, arm `heldout`.
3. Exploration runs, alternating arms (frontier, nbv, frontier, nbv, …), each from the same marked start pose with the same `mission.time_budget_s`. If the GauSS-MI planner doesn't fit on the Jetson, the nbv arm runs with the proxy (arm `nbv_proxy`).

### 7.2 Exposure lock

At the start of each session, run auto-exposure for ~10 s while pointed at the room's average scene. Read the settled exposure time, ISO and color temperature (`oakd_publisher` logs them once a second), then relaunch with those as `rgb_exposure_us`, `rgb_iso` and `rgb_white_balance_k` (`OAKD_ARGS`) for every pass in the session.

### 7.3 Metrics (batch reconstruction only)

| Metric | Definition |
|---|---|
| PSNR, SSIM, LPIPS | On the held-out views after pose refinement. LPIPS uses AlexNet, the usual 3DGS convention. Mean ± std over views, then over seeds |
| Observed coverage vs time | Voxelize the held-out session's GLIM map at `eval.coverage.voxel_m` inside the room bounds. A voxel counts as observed once a training frame's depth (≤ `depth_max_m`) lands in it. This gives a curve over exploration time, and its area under the curve. It depends on the policy only, not the splat |
| Reconstruction completeness | Share of reference voxels within `eval.coverage.surface_dist_m` of a Gaussian with opacity ≥ `eval.coverage.min_opacity` |
| Path length | Summed from the offline GLIM trajectory between mission start and end (the same estimator for every arm) |
| Exploration time | Mission `start` → `end`, or budget exhausted |
| Proxy agreement | §4.7, from stage 3 |

## 8. Config schema

All under `ros2_ws_offboard/src/gs_explore/config/`. Shared sections mean the same thing everywhere. Paths never appear in configs; they come from CLI arguments. Strings may use `${ENV_VAR}`. Loading is strict: unknown keys are errors.

| File | Mode | Used by |
|---|---|---|
| `onboard.yaml` | online, `uncertainty.method: gaussmi`, `log_proxy: true` | the GauSS-MI planner on the Jetson; `replay`; `proxy-eval` |
| `onboard_proxy.yaml` | online, `uncertainty.method: proxy` | the fallback planner; identical to `onboard.yaml` otherwise |
| `offline.yaml` | offline | the benchmark: NRP `prep` and `retrain` |
| `jetson.yaml` | offline | `gs-explore train` on the Jetson (a splat from a bag; not a benchmark) |
| `jetson_hq.yaml` | offline | denser keyframes, 30k iterations |
| `jetson_best.yaml` | offline | `jetson_hq.yaml` + the splat-quality options (§6.4); provisional until the ablation has run |

| Section | Online | Offline | Notes |
|---|---|---|---|
| `schema_version`, `mode`, `seed` | ✓ | ✓ | `seed` in offline mode is overridden by `--seed` |
| `devices` | train, score | train | e.g. `cuda:0` |
| `camera`, `keyframes`, `model`, `strategy` | ✓ | ✓ | the keyframe rule is the same in every file; `model.type` / `rasterize_mode` are offline-only (§6.4) |
| `train` | `iters_per_cycle`, `cycle_time_limit_s` (gaussmi only) | `iters`, `wall_clock_limit_s`; `pose_opt`, `appearance` (§6.4) | loss weights, learning rates |
| `uncertainty` (+ `proxy`), `planner`, `mission`, `online`, `ros` | ✓ | | |
| `export`, `align`, `eval` | | ✓ | |

## 9. Validation plan

1. **OAK-D:** the §2.1 checks.
2. **Jetson GPU:** build `rover-splat`, run `python -m gs_explore selftest --config onboard.yaml` (via `scripts/splat_from_bag.sh --selftest --config ...`). Gives iterations/s and peak memory at the onboard settings.
3. **Memory with the full stack:** `nbv_explore.sh` + `gs_mapper.sh` with the rover still; watch `tegrastats`. Decide GauSS-MI vs proxy per §4.5.
4. **Open-loop replay** of a recorded teleop run: `python -m gs_explore replay --config onboard.yaml` (and `onboard_proxy.yaml`). Check cycle times and goal sanity.
5. **First batch on NRP:** a held-out pass and one teleop bag through `nrp_batch.sh` (prep, then a small-budget retrain). Check that renders look right and PSNR rises.
6. **Noise floor:** the same run, same seed, retrained twice, then 3 seeds.
7. **Uncertainty spike:** compare our GauSS-MI candidate ranking against the reference code on its example rosbag (rank correlation).
8. **Closed loop**, then benchmark sessions.

## 10. Open questions

1. **NRP storage.** Bucket name, the in-cluster and public S3 endpoints, and the S3 keys Secret. Check NRP's S3 docs for both endpoints.
2. **Which A100 variant** to pin for the benchmark batch (`kubectl get nodes -L nvidia.com/gpu.product`).
3. **Budgets.** Offline `train.iters` (draft 30k, must fit 45 min on the pinned A100); onboard `iters_per_cycle` and the Gaussian cap, after the self-test and the memory check.
4. **Does the splat fit onboard?** If not, the uncertainty arm runs with the proxy (`nbv_proxy`), and the GauSS-MI comparison comes from stage 3 only. Confirm with Prof. Silberman that this framing is acceptable.
5. **Runs per arm and time budget.** Draft: 3 physical runs per arm per session, 10 min each, 3 training seeds per run.
6. **Frontier baseline pacing.** It drives continuously while the NBV arm stops to plan, and both count toward exploration time. Keep the baseline as built (draft), or add matching pauses?
7. **Arm B (3D frontier):** still pending advisor approval. If it goes ahead, it reuses all of this unchanged.
8. **Candidate source.** Planar candidates from the planner's own depth grid (as built) vs slam_toolbox's `/map` free space.
9. **IR dot projector** on or off for benchmark runs, decided by check §2.1-5.

**Resolved:**
- 2026-11-23: GLIM passed live indoor teleop mapping, so the planner uses GLIM poses. The `map → glim_map` TF bridge is approved. Offline retrains run on NRP A100s under §6.2's rules.
- 2026-11-30: no live link to NRP. The planner runs onboard (small splat, or the view-count proxy as fallback); NRP runs batch Jobs after each run, with data through S3.
