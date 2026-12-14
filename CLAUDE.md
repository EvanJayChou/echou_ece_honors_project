# CLAUDE.md

ECE Honors project (FA26 → WI27, advisors Prof. Silberman and Prof. Nguyen): **Uncertainty-Guided Autonomous Exploration via Online 3D Gaussian Splatting** on an Ackermann rover (Jetson Orin Nano, Livox Mid-360, OAK-D Pro, VESC). Original proposal: [docs/proposal.pdf](docs/proposal.pdf). This file records the plan as refined since then; where they differ, this file is current.

## Research question

We benchmark **exploration policies**, not SLAM systems. The arms differ only in *which map drives goal selection*; everything else is held fixed.

| Arm | Goal selection driven by | Status |
|-----|--------------------------|--------|
| A. 2D frontier (baseline) | slam_toolbox occupancy grid (`/map`) | Implemented: `ros2_ws/src/frontier_explorer` |
| B. 3D frontier (extension) | GLIM 3D point-cloud map (voxel frontiers / unseen 3D regions) | Not started. Added scope beyond the proposal; confirm with Prof. Silberman before building |
| C. Uncertainty-guided NBV (contribution) | Per-Gaussian reconstruction uncertainty of a small live splat on the Jetson (GauSS-MI-style); fallback: per-voxel view-count proxy | Planner implemented (`gs_explore` `explorer_node`), not run on the rover yet |

SLAM and 3DGS are not competitors: SLAM supplies poses, and 3DGS consumes them to build the splat. Don't frame results as "GLIM vs. 3DGS" or "SLAM Toolbox vs. 3DGS".

### Fair-comparison rules (apply to every arm)

1. **Same localization in every arm.** Planned pose source for keyframes: GLIM 6-DoF. The EKF runs `two_d_mode`, so its camera poses are planar (fixed z, roll and pitch), which is poor for 3DGS.
2. **Every arm gets the same splat:** the headline metrics come from the NRP batch reconstruction of each run's bag, never from the onboard planner's map. The planner can also run in shadow mode (scores and logs only) during frontier runs.
3. **Same rover, Nav2 stack (Regulated Pure Pursuit, Ackermann), room, start pose and time budget.** Exploration goals reach Nav2 as ordinary goal poses; no custom motion planner.
4. **Metrics:** coverage efficiency (explored area/volume vs. time and distance), reconstruction quality (PSNR on held-out views, geometric accuracy). PSNR doesn't apply to GLIM's point cloud, so a GLIM-map vs. splat geometry comparison is at most a secondary result.

## Architecture

The design decision behind the split (and part of the honors design requirement): **the closed loop never leaves the rover**; only after-the-fact batch work runs off-board, so a Wi-Fi drop can't affect localization, control or goal selection. Changed 2026-11-30 (no lab GPU, no NRP streaming, latency): docs/3dgs_design.md §1.

| Where | Runs |
|-------|------|
| Onboard (Jetson) | Sensor drivers, EKF (`robot_localization`), slam_toolbox, GLIM + `tree_bridge`, Nav2 (planner + controller), `frontier_explorer`, `keyframe_bridge`, and the NBV planner `gs_explore explorer_node`: a small incremental splat + GauSS-MI (`onboard.yaml`, rover-splat image), or the no-GPU view-count proxy (`onboard_proxy.yaml`) if the Jetson can't keep up |
| Off-board (NRP), batch only | After each run: bag → S3 → three Jobs (prep: export + align; retrain: the benchmark splat + metrics; proxy-eval: proxy vs GauSS-MI on that splat). Pods pull, work, push, exit (no idle pods) |

**Migration status (2026-11-13):** slam_toolbox, the full Nav2 stack and `frontier_explorer` now run on the Jetson by default (`onboard.launch.py use_nav2:=true use_explorer:=true`, launched by `scripts/explore.sh`). `offboard_nav` was removed; `ros2_ws_offboard/` now holds only the 3DGS package. Off-board SLAM remains opt-in: `--offboard-slam` on the rover scripts plus `scripts/offboard.sh slam`, which reads `robot_slam/config/slam_toolbox.yaml` (the only copy). **Not yet run on hardware.** Remaining:
- First on-Jetson run of `scripts/explore.sh`: check that all Nav2 lifecycle nodes reach `active`, then send a manual 2D Goal Pose before starting the explorer.
- Measure memory with GLIM + slam_toolbox + Nav2 + explorer together (`jtop`/`tegrastats` on the host). GLIM alone peaked at 3.1 GB of 7.3 GB on the demo bag. If it doesn't fit, move GLIM off-board, not SLAM.
- Update `docs/software_systems.md` and `docs/full_stage_testing.md` to match.

### TF trees

```
robot: map ─(slam_toolbox)→ odom ─(ekf_local)→ base_link ─(URDF)→ livox_frame, oakd_link, oakd_camera_optical_frame
GLIM:  glim_map → glim_odom → glim_imu → glim_lidar   (separate tree on purpose; see docs/glim.md "TF frames")
```

`tree_bridge` (started by `glim.launch.py`) adds one edge, `map → glim_map`, so the trees are joined without giving `odom` or `base_link` a second parent. `keyframe_bridge` (default `pose_source:=glim`) poses keyframes in `glim_map` with GLIM 6-DoF; the planner plans in `glim_map` and sends Nav2 goals in `map` through that edge. Never give `odom` or `base_link` two TF parents.

## Roadmap

**Q1 (FA26): mapping + baseline**
- [x] Onboard stack on Orin Nano / JetPack 7.2 / Ubuntu 24.04 / ROS 2 Jazzy, in Docker
- [x] Frontier-exploration baseline (arm A)
- [x] GLIM integrated (validated on a demo bag only)
- [x] GLIM on live sensors: indoor test passed in manual teleop mapping (2026-11); not yet used during autonomous exploration. docs/glim.md §5 still needs the results written up
- [x] Move SLAM/Nav2/explorer onboard (code + docs; hardware run pending)
- [x] GLIM 6-DoF poses → `keyframe_bridge`, `tree_bridge` (code; hardware run pending)
- [x] `gs_explore` package: mapper, GauSS-MI scoring, export/align/retrain, replay (2026-11-30; CPU-tested, not yet run on a GPU)
- [x] Plan change (2026-11-30): onboard planner (`explorer_node`, splat or view-count proxy), NRP batch stages over S3 (`scripts/nrp_batch.sh`). CPU-tested only
- [ ] Export a real rover bag (Step 2), then a first batch on NRP (S3 bucket + Secret needed)
- [ ] Jetson: build rover-splat, `selftest` with `onboard.yaml`, memory with the full stack → GauSS-MI or proxy onboard
- [x] RViz config for GLIM output: `robot_slam/rviz/glim.rviz` (fixed frame `glim_map`, `/glim_ros/map` with Transient Local durability)

**Q2 (WI27): close the loop**
- [ ] Closed-loop runs with the onboard planner (arm C), goals to Nav2; proxy-vs-GauSS-MI results from proxy-eval
- [ ] (Optional, pending advisor OK) 3D frontier over GLIM's map (arm B)
- [ ] Evaluation harness and benchmark runs in a shared indoor room

## Repo layout

- `ros2_ws/src/`: onboard packages. `robot_slam` (launch files, EKF/Nav2/slam_toolbox/GLIM configs, URDF, RViz, `scan_relay_node`, `cmd_vel_to_ackermann_node`), `frontier_explorer`, `livox_bringup`, `livox_ros_driver2` (git submodule), `oakd_publisher`, `keyframe_bridge`, `exploration_msgs` (unused since the planner moved onboard), `ackermann_mux`, `vesc`, `ucsd_robocar_hub2`
- `ros2_ws_offboard/`: `src/gs_explore`, which despite the folder name runs on both sides: the onboard planner node (`gs_explore.ros.explorer_node`), GauSS-MI and view-count scoring, and the NRP batch CLI (`export`/`align`/`prep`/`retrain`/`proxy-eval`/`push`/`train`/`selftest`/`replay`/`view`/`export-ns`/`eval-splat`/`eval-map`/`map-ablation`; see its README for what is verified). Also `docker/Dockerfile.retrain` (NRP batch image) and `deploy/nrp/` (`render_job.py` + `nrp.env`).
- `scripts/`: one-command launchers per test; logs go to `/tmp/rover/`
- `docker/`: dev container (`docker/dev.sh up|shell|down`); `Dockerfile.splat` (rover-splat: NGC PyTorch + gsplat + minimal ROS 2 Jazzy, for the onboard GauSS-MI planner and offline splats on the Jetson)
- `docs/`: see the README's Documentation list. `glim.md`, `software_systems.md` and `full_stage_testing.md` are the most relevant to this plan.

## Common commands

Full reference (where each script runs, options, outputs): [docs/scripts.md](docs/scripts.md). Keep it in sync when adding or changing a script.

```bash
docker/dev.sh up && docker/dev.sh shell          # dev container on the Jetson
scripts/build.sh onboard                          # offboard builds gs_explore (pip deps per its README)
scripts/teleop_slam.sh [--joy] [--rviz]           # teleop + onboard slam_toolbox
scripts/explore.sh [--auto-start] [--rviz]        # frontier exploration, all on the Jetson
scripts/{teleop_slam,explore}.sh --offboard-slam  # opt-in: pair with scripts/offboard.sh slam on the GPU machine
ros2 topic pub --once /mission/control std_msgs/msg/String "data: start"   # start exploring ("end" to stop)
ros2 launch robot_slam glim.launch.py             # GLIM (GPU); use_gpu:=false for CPU fallback
scripts/record.sh [--no-images]                   # MCAP bag into bags/ for offline GLIM/3DGS
scripts/teleop_3dgs.sh [--joy] [--record]        # Jetson HOST: teleop + GLIM + live 3DGS map (/gs_explore/render, /gs_explore/gaussians); no planner
scripts/view_splat.sh <ply|dir> | --latest [--watch]   # Jetson HOST: browse a splat at http://<jetson>:8080 (gsplat renders on the Jetson)
scripts/nbv_explore.sh [--proxy] [--shadow]      # NBV exploration (arm C); --proxy = no-GPU planner in the dev container
scripts/gs_mapper.sh [--shadow]                   # Jetson HOST: the GauSS-MI planner (rover-splat image), with nbv_explore.sh
scripts/record.sh --benchmark --arm <frontier|nbv|nbv_proxy|heldout>   # benchmark bag (incl. /gs_explore/cycle)
python -m gs_explore export|align|prep|retrain|proxy-eval|push|train|selftest|replay|view|export-ns|eval-splat|eval-map|map-ablation   # ros2_ws_offboard/src/gs_explore
scripts/splat_from_bag.sh [--selftest|--glim-only] bags/<bag>  # Jetson host, stack stopped: GLIM [-> export -> splat]
scripts/map_ablation.sh [check|baseline|run|status|eval DIR] [--background]   # Jetson host: flatten/prune/LiDAR-depth ablation + eval-map
scripts/calib_record.sh                           # dev container: static LiDAR+camera bags, one per placement
scripts/calib_lidar_cam.sh build | all bags/calib_<ts> | view bags/calib_<ts>   # Jetson host: OAK-D<->Mid-360 extrinsic (dvlc)
scripts/nrp_batch.sh bags/<bag> --arm A --session S --heldout RUN [--dry-run|--upload-only|--skip-upload]   # NRP batch
```

## Conventions

- **IMUs:** the EKF fuses the **OAK-D Pro IMU** (`/oakd/imu`, yaw rate only; gyro bias calibrated at startup, so keep the rover still). GLIM uses the **Mid-360's built-in IMU** (`/livox/imu`), which shares the LiDAR's clock and housing; tight LiDAR-inertial coupling needs that. Don't swap GLIM onto the OAK-D IMU without a time-sync and extrinsic calibration plan.

- Mount offsets are in `robot_slam/urdf/robot.urdf.xacro`; keep `glim.launch.py`'s fallback static TF in sync with it.
- There is one `slam_toolbox.yaml` and one Nav2 params file (`nav2_params_onboard.yaml`), both in `robot_slam/config/`. Don't reintroduce off-board copies.
- GLIM config changes go in `robot_slam/config/glim/` with a `[rover]` comment, and are listed in its README.
- Keep CUDA and GLIM inside Docker; never install them on the Jetson host.
- Nav2 drives the base via `/cmd_vel` → `cmd_vel_to_ackermann_node` → `/ackermann_cmd`. Keyboard teleop does not override Nav2.
