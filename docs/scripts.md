# Scripts reference

Every launcher in [`scripts/`](../scripts): what it's for, where to run it, and what it leaves behind. Each script's header comment has the full option list (`scripts/<name>.sh --help` prints it for the newer ones); this page is the map.

For what to check during each test, see [ros2_testing.md](ros2_testing.md). For startup timing, logs and troubleshooting, see [full_stage_testing.md](full_stage_testing.md).

## Where each script runs

Scripts run in one of three places. Running one in the wrong place is the most common mistake: a host script inside the container stops with "docker not found".

| Where | How to get there | Scripts |
|-------|------------------|---------|
| **Dev container** (`rover-dev`) | `docker/dev.sh up && docker/dev.sh shell` | everything that talks to the sensors, VESC or ROS graph: `build`, `sensors`, `teleop*` (except `teleop_3dgs`), `explore`, `nbv_explore`, `record`, `calib_record` |
| **Jetson host** | a normal terminal on the Jetson (prompt `jetson@UCSD-Blue-Robocar`) | scripts that start their own Docker containers: `teleop_3dgs`, `gs_mapper`, `view_splat`, `splat_from_bag`, `splat_ablation`, `map_ablation`, `calib_lidar_cam` |
| **Any machine** | | `nrp_batch` (needs `kubectl` + the NRP kubeconfig), `offboard` (a GPU machine with ROS 2 on the rover's network) |

Docker images the host scripts use (build each once on the Jetson):

| Image | Build | Used by |
|-------|-------|---------|
| `rover:jazzy` | `docker compose -f docker/compose.yaml build` | the dev container; GLIM in `splat_from_bag` |
| `rover-splat:latest` | `docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/` | `gs_mapper`, `teleop_3dgs`, `view_splat`, `splat_*`, `map_ablation` |
| `rover-calib:jazzy` | `scripts/calib_lidar_cam.sh build` (1–2 h) | `calib_lidar_cam` |

**Common to all scripts:** one log per component in `/tmp/rover/` (`LOG_DIR` overrides it); Ctrl+C stops everything the script started. Environment overrides: `VESC_PORT` (default `/dev/vesc`), `LIVOX_IP` (default `192.168.1.124`), `ROS_DOMAIN_ID` (scripts print the one in use; every machine on one graph must match), `ROS_DISTRO_NAME`, `OAKD_ARGS` (extra `oakd_publisher` launch arguments, e.g. `"fps:=5"`). Bags go to `bags/`, run packages to `runs/`, splats to `splats/`; all three are git-ignored.

**Keep the rover still for the first ~8 s** of any script that starts the OAK-D (gyro bias calibration) or GLIM (initial IMU state).

## Which script do I want?

| I want to… | Run |
|------------|-----|
| build the workspace after a C++ change or a new file | `scripts/build.sh onboard` |
| check the sensors publish | `scripts/sensors.sh` |
| just drive | `scripts/teleop.sh [--joy]` |
| drive while building a 2D map (slam_toolbox) | `scripts/teleop_slam.sh [--joy]` |
| drive while building a 3D map (GLIM) | `scripts/teleop_glim.sh [--joy]` |
| drive while a 3DGS splat builds live | `scripts/teleop_3dgs.sh [--joy]` (host) |
| record a bag to make a splat from later | `scripts/teleop_glim.sh --3dgs --record`, or a teleop script + `scripts/record.sh` in a second shell |
| turn a bag into a splat | `scripts/splat_from_bag.sh bags/<bag>` (host) |
| look at a splat | `scripts/view_splat.sh splats/<run>` (host), then `http://<jetson>:8080` |
| explore autonomously, frontier baseline (arm A) | `scripts/explore.sh` |
| explore autonomously, NBV planner (arm C) | `scripts/nbv_explore.sh [--proxy]` (+ `scripts/gs_mapper.sh` on the host without `--proxy`) |
| record a benchmark run | `scripts/record.sh --benchmark --arm <arm>` next to the explore script |
| reconstruct a benchmark run on NRP | `scripts/nrp_batch.sh bags/<bag> --arm <arm> --session <id> --heldout <run>` |
| compare splat training options | `scripts/splat_ablation.sh` (host) |
| compare map-cleanup options (flatten/prune) | `scripts/map_ablation.sh` (host) |
| calibrate the camera against the LiDAR | `scripts/calib_record.sh`, then `scripts/calib_lidar_cam.sh all bags/calib_<ts>` (host) |

## Build and bench checks

### `build.sh` (dev container)
Builds a workspace with the Livox driver workarounds (copies the driver's `package_ROS2.xml`, passes its CMake flags). Use it instead of a bare `colcon build`.
```bash
scripts/build.sh onboard            # the packages the rover needs (default)
scripts/build.sh onboard --all      # every package in ros2_ws/src
scripts/build.sh onboard --clean    # wipe build/ install/ log/ first
scripts/build.sh offboard           # ros2_ws_offboard (gs_explore)
```
Needs the `livox_ros_driver2` submodule at the commit the image's Livox SDK matches (`LIVOX_DRIVER_REF` in `docker/Dockerfile`).

### `sensors.sh` (dev container)
Only the sensors, for bench checks: Mid-360 (`/livox/lidar`, `/livox/imu`, `/scan`) and OAK-D Pro (`/oakd/color/*`, `/oakd/depth/*`, `/oakd/imu`). Reports which topics publish.
```bash
scripts/sensors.sh [--lidar | --oakd]
```

### `oakd_align_check.py` (dev container, sensors running)
Saves one OAK-D colour + depth pair and a 50/50 blend to check that depth is aligned to colour: edges should line up everywhere, corners included.
```bash
python3 scripts/oakd_align_check.py [--out /tmp/rover/oakd_align] [--max-depth 5.0]
```

## Driving and mapping

### `teleop.sh` (dev container)
VESC stack + keyboard teleop, no sensors. Publishes wheel odometry `/vesc_odom`.
```bash
scripts/teleop.sh [--joy]           # --joy: Logitech F710 gamepad
```

### `teleop_slam.sh` (dev container)
Teleop while slam_toolbox builds a 2D map: LiDAR → `/scan`, OAK-D IMU, VESC, scan relay, EKF, robot_state_publisher (URDF TF), slam_toolbox.
```bash
scripts/teleop_slam.sh [--joy] [--headless] [--rviz] [--keyframes] [--offboard-slam]
```
`--headless`: no teleop, drive from another shell. `--keyframes`: also `keyframe_bridge` (posed RGB-D keyframes; GLIM poses by default, so start GLIM too). `--offboard-slam`: no SLAM here; pair with `scripts/offboard.sh slam`.

### `teleop_glim.sh` (dev container)
Teleop while GLIM builds a 3D LiDAR-inertial map. On its own it runs only LiDAR, VESC and GLIM (no OAK-D, EKF or slam_toolbox). Ctrl+C (or `q`) stops driving, then waits for GLIM to optimize and write its dump to `maps/custom/glim_<date>_<time>/` (`GLIM_DUMP_PATH` overrides). Details: [glim.md](glim.md) §3.
```bash
scripts/teleop_glim.sh [--joy] [--cpu] [--headless] [--record] [--3dgs]
```
`--3dgs` adds the OAK-D, URDF TF + EKF, and `keyframe_bridge`; with it, `--record` records a full bag with images, the right input for `splat_from_bag.sh`. Without `--3dgs`, `--record` is LiDAR/IMU/TF only.

### `teleop_3dgs.sh` (Jetson host)
Drive by hand while a 3DGS map builds live on the Jetson: starts `gs_mapper.sh --live-map` (rover-splat image) and `teleop_glim.sh --3dgs` in the dev container. Watch `/gs_explore/render` (camera | render | uncertainty), `/gs_explore/gaussians`, `/gs_explore/status`. The splat is saved to `/tmp/rover/live_map_<time>/` every minute and on exit.
```bash
scripts/teleop_3dgs.sh [--joy] [--record] [--config FILE]
```

### `offboard.sh` (GPU machine)
Opt-in off-board slam_toolbox, reading the config from this checkout. Pairs with `--offboard-slam` on `teleop_slam.sh` or `explore.sh`.
```bash
scripts/offboard.sh slam [--rviz]
```

## Autonomous exploration

Start and stop exploring (every explorer listens):
```bash
ros2 topic pub --once /mission/control std_msgs/msg/String "data: start"   # "end" to stop
```

### `explore.sh` (dev container): arm A
Frontier exploration, all on the Jetson: sensors, VESC, EKF, slam_toolbox, the full Nav2 stack, `cmd_vel_to_ackermann_node`, `frontier_explorer`.
```bash
scripts/explore.sh [--auto-start] [--rviz] [--keyframes] [--offboard-slam]
```

### `nbv_explore.sh` (dev container): arm C
Uncertainty-guided exploration: the `explore.sh` stack plus GLIM (+ `tree_bridge`), `keyframe_bridge` and the next-best-view planner. Design: [3dgs_design.md](3dgs_design.md) §4.
```bash
scripts/nbv_explore.sh --proxy            # view-count planner, runs right here (no GPU)
scripts/nbv_explore.sh                    # everything but the GauSS-MI planner; then gs_mapper.sh on the host
scripts/nbv_explore.sh --shadow [--proxy] # frontier arm: frontier_explorer drives, planner only scores and logs
```
`PLANNER_CONFIG` overrides the planner config.

### `gs_mapper.sh` (Jetson host)
The GauSS-MI planner in the rover-splat image, joining the dev container's ROS graph. Trains a small splat from `/keyframe/*`, scores candidate views, sends Nav2 goals; every decision is published on `/gs_explore/cycle`. Output in `/tmp/rover/planner_<time>/`.
```bash
scripts/gs_mapper.sh [--config FILE] [--shadow] [--auto-start]
scripts/gs_mapper.sh --live-map           # mapping only, no planner (what teleop_3dgs.sh uses)
```

## Recording

### `record.sh` (dev container, next to a running stack)
Records raw sensors to an MCAP bag in `bags/rover_<date>_<time>/`. Start the stack first (any teleop or explore script) so `/tf_static` with the URDF mount TF is there: `sensors.sh` alone does not publish it, and `splat_from_bag.sh` needs it. Ctrl+C closes the bag.
```bash
scripts/record.sh                   # LiDAR + IMU, OAK-D RGB-D + camera_info, /oakd/imu, /vesc_odom, TF
scripts/record.sh --no-images       # LiDAR/IMU/TF only: enough for GLIM, much smaller
scripts/record.sh --no-compress     # plain MCAP if zstd can't keep up
scripts/record.sh --benchmark --arm <frontier|nbv|nbv_proxy|heldout>   # + mission/planner/Nav2 topics; named <date>_<arm>_<nn>
```
Benchmark sessions run the OAK-D at 5 fps with exposure and white balance locked: `OAKD_ARGS="fps:=5 rgb_exposure_us:=<us> rgb_iso:=<iso> rgb_white_balance_k:=<K>"` on the launcher ([3dgs_design.md](3dgs_design.md) §7.2).

## Offline 3DGS (Jetson host, robot stack stopped)

These need most of the Jetson's 8 GB, so they refuse to start with less than 5 GB free (`--force` skips the check). All are re-runnable: finished steps are skipped and training resumes from its checkpoint.

### `splat_from_bag.sh`
Bag → splat: GLIM re-run on the bag (camera poses) → `export` (run package in `runs/<id>/`) → `train` (splat in `splats/<id>/`).
```bash
scripts/splat_from_bag.sh bags/<bag> [--run-id ID] [--iters N] [--config FILE]
scripts/splat_from_bag.sh bags/<bag> --glim-only     # GLIM dump only (before nrp_batch.sh)
scripts/splat_from_bag.sh --selftest [--config FILE] # does gsplat work on this GPU, how fast
```
The bag needs `/livox/lidar`, `/livox/imu`, `/oakd/{color,depth}/image_raw`, `/oakd/color/camera_info` and `/tf_static`.

### `view_splat.sh`
Browse a splat in a web browser; gsplat renders on the Jetson. Open `http://localhost:8080` on the Jetson or `http://<jetson-ip>:8080` from a laptop.
```bash
scripts/view_splat.sh splats/<run>         # or any .ply / directory in the checkout or /tmp/rover
scripts/view_splat.sh --latest [--watch]   # newest /tmp/rover/live_map_*; --watch reloads during a live run
```

### `splat_ablation.sh` (+ `splat_ablation.py`)
Which **training options** help (anti-aliasing, pose refinement, exposure, 2DGS…): selftest per option, one short training run per arm, table in `splats/ablation_<run>/results.md`. `--final` trains the winner (`config/jetson_best.yaml`) at full budget and compares it with the baseline. `splat_ablation.py` writes the per-arm configs.
```bash
scripts/splat_ablation.sh [--run ID] [--iters N] [--arms "a b"]
scripts/splat_ablation.sh --final [--run ID]
```

### `map_ablation.sh`
Which **map-cleanup options** help (flatten regularization, pruning, LiDAR depth supervision), scored by `eval-map` (photometric, depth vs LiDAR, geometry vs the GLIM map, Gaussian stats, drift figures). Output in `splats/map_ablation_<run>/`; read `results.md`.
```bash
scripts/map_ablation.sh check          # tests + GPU selftest (~5 min)
scripts/map_ablation.sh baseline       # eval-map of the existing splat, no training (~5 min)
scripts/map_ablation.sh --background   # everything (~3 h); follow with: scripts/map_ablation.sh status
scripts/map_ablation.sh eval <splat dir>
```

### `nrp_batch.sh` (any machine with kubectl)
After a benchmark run: uploads the bag to NRP's S3 and runs the batch Jobs one after another (prep → retrain → proxy-eval). Needs the bag's GLIM dump first (`splat_from_bag.sh --glim-only`) and `ros2_ws_offboard/deploy/nrp/nrp.env`. Design: [3dgs_design.md](3dgs_design.md) §6.
```bash
scripts/nrp_batch.sh bags/<bag> --arm <arm> --session <id> --heldout <run> [--dry-run]
scripts/nrp_batch.sh bags/<bag> ... --upload-only     # on the Jetson; submit later with --skip-upload
```

## Calibration

Camera ↔ LiDAR extrinsic, with koide3's direct_visual_lidar_calibration. Redo it whenever either sensor is remounted. The result goes into `oakd_joint` in `robot_slam/urdf/robot.urdf.xacro`; bags keep the extrinsic they were recorded with (in `/tf_static`).

### `calib_record.sh` (dev container)
One static bag per placement in `bags/calib_<date>_<time>/place_NN/`. At each placement: park, hands off, Enter; it records 20 s. Aim for 6–8 placements 1.5–6 m from things with shape and texture (shelves, door frames, furniture), at camera height or above (the Mid-360 sees nothing below 7° under the horizon), with nothing moving. `q` finishes. Starts the sensors if they aren't running.
```bash
scripts/calib_record.sh [--seconds 20] [--out bags/calib_<name>]
```

### `calib_lidar_cam.sh` (Jetson host)
Runs the calibration in the rover-calib image and prints the result. Each step skips work already done (`--force` redoes it); results in `<bags>/dvlc/`.
```bash
scripts/calib_lidar_cam.sh build                   # the image, once (~1–2 h)
scripts/calib_lidar_cam.sh all bags/calib_<ts>     # preprocess + initial guess + calibrate + result
scripts/calib_lidar_cam.sh view bags/calib_<ts>    # LiDAR over the image (needs a display or ssh -X)
scripts/calib_lidar_cam.sh guess bags/calib_<ts> --manual --force   # pick point pairs by hand if it lands somewhere odd
```
`result` prints the rotation/translation change from the current URDF and the `<origin>` line for `oakd_joint`; it does not edit the URDF. `calib_tools.py` does that arithmetic (`python3 scripts/calib_tools.py nominal` prints the extrinsic the URDF currently implies).

## Typical sequences

**Bag → splat**
```bash
# dev container
scripts/teleop_glim.sh --3dgs --record        # drive slowly; Ctrl+C when done
# Jetson host
scripts/splat_from_bag.sh bags/rover_<date>_<time>
scripts/view_splat.sh splats/rover_<date>_<time>
```

**Benchmark run (arm C, proxy planner)**
```bash
# dev container, shell 1
scripts/nbv_explore.sh --proxy
# dev container, shell 2
scripts/record.sh --benchmark --arm nbv_proxy
ros2 topic pub --once /mission/control std_msgs/msg/String "data: start"
# afterwards, Jetson host
scripts/splat_from_bag.sh --glim-only bags/<bag>
scripts/nrp_batch.sh bags/<bag> --arm nbv_proxy --session <id> --heldout <run>
```

**Calibration**
```bash
scripts/calib_record.sh                               # dev container
scripts/calib_lidar_cam.sh all bags/calib_<ts>        # Jetson host
scripts/calib_lidar_cam.sh view bags/calib_<ts>       # check it, then paste the <origin> into the URDF
scripts/build.sh onboard                              # dev container: install the new URDF
```

## Helpers (not run directly)

- `common.sh`: sourced by the launchers: logging, workspace sourcing, background processes with a cleanup trap, topic-rate checks, sensor preflight checks.
- `splat_ablation.py`: config generator for `splat_ablation.sh`.
- `calib_tools.py`: transform arithmetic for `calib_lidar_cam.sh`.
