# 3DGS Workspace (`gs_explore`)

Home of the 3DGS half of the project. Since 2026-11-30 the name is historical: the
package runs on **both** sides. Design: [docs/3dgs_design.md](../docs/3dgs_design.md).

- **Onboard (Jetson):** the next-best-view planner (`gs_explore.ros.explorer_node`): a
  small live splat with GauSS-MI uncertainty, or the no-GPU view-count proxy. Launched by
  `scripts/nbv_explore.sh` (+ `scripts/gs_mapper.sh` on the host for the splat).
- **Off-board (NRP), batch only:** after each run, `scripts/nrp_batch.sh` uploads the bag
  to S3 and runs three Jobs: prep (export + align), retrain (the benchmark splat and
  metrics), proxy-eval (proxy vs GauSS-MI). Nothing streams into the cluster.

| Path | What |
|---|---|
| [`src/gs_explore/`](src/gs_explore/README.md) | The package: planner node, GauSS-MI and proxy scoring, the `export` / `align` / `prep` / `retrain` / `proxy-eval` / `push` / `train` / `selftest` / `replay` CLI, CPU test suite |
| `docker/Dockerfile.retrain` | NRP batch image (PyTorch + compiled gsplat + gs_explore), no ROS |
| `deploy/nrp/` | `render_job.py` (Job manifests + NRP rule checks) and `nrp.env` settings; run with `scripts/nrp_batch.sh` |

`scripts/build.sh offboard` builds `gs_explore` as an `ament_python` package (for
`ros2 run gs_explore explorer_node`); the scripts also run it straight from this
checkout with `PYTHONPATH`. Python dependencies (PyTorch, gsplat, rosbags, boto3, ...)
come from pip or the Docker images; see the package README.

The rest of the robot runs in `../ros2_ws`: sensors, EKF, slam_toolbox, GLIM,
the full Nav2 stack and `frontier_explorer`.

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
