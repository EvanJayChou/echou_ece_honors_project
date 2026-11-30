# Off-board Workspace (3DGS)

Home of the compute-heavy, off-board half of the project: the 3DGS mapper, the
per-Gaussian uncertainty estimator, next-best-view selection, and the offline
retrain pipeline that produces the benchmark metrics. Design:
[docs/3dgs_design.md](../docs/3dgs_design.md).

| Path | What |
|---|---|
| [`src/gs_explore/`](src/gs_explore/README.md) | The package: mapper, GauSS-MI scoring, planning session, `export` / `align` / `retrain` / `replay` CLI, CPU test suite |
| `docker/Dockerfile.retrain` | NRP image (PyTorch + compiled gsplat + gs_explore), no ROS |
| `deploy/nrp/` | NRP Job template and `nrp.env` settings; submit with `scripts/nrp_retrain.sh` |

`scripts/build.sh offboard` builds `gs_explore` as an `ament_python` package. Its
Python dependencies (PyTorch, gsplat, rosbags, ...) are installed with pip; see the
package README. There is no off-board GPU machine (2026-11-23): retrains run on NRP,
and where the live mapper runs is still open (design §4.6). Until then the planner
runs over recorded runs with `python -m gs_explore replay`.

Everything else runs on the Jetson in `../ros2_ws`: sensors, EKF, slam_toolbox,
the full Nav2 stack and `frontier_explorer` (see
`../ros2_ws/src/robot_slam/launch/onboard.launch.py`). That way a Wi-Fi drop can't
break localization or control.

## Opt-in: SLAM on this machine

For comparison runs only. It needs ROS 2 Jazzy and slam_toolbox installed, but no
build: `scripts/offboard.sh` reads `ros2_ws/src/robot_slam/config/slam_toolbox.yaml`
from this checkout.

```bash
scripts/offboard.sh slam [--rviz]          # this machine
scripts/teleop_slam.sh --offboard-slam     # rover, teleop
scripts/explore.sh --offboard-slam         # or rover, exploration
```

Both machines must share a `ROS_DOMAIN_ID` and be able to discover each other
(static peer list or a DDS discovery server). Default UDP multicast is often
blocked on lab Wi-Fi, so test it before relying on it.
