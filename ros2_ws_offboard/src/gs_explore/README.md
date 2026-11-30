# gs_explore

The off-board 3D Gaussian Splatting package: a gsplat-based mapper, GauSS-MI-style per-Gaussian reliability and next-best-view scoring, and the offline pipeline that produces every benchmark metric. Design: [docs/3dgs_design.md](../../../docs/3dgs_design.md).

## What's in it

| Path | What | Needs |
|---|---|---|
| `gs_explore/core/` | Config schema, geometry, the shared keyframe rule, run-package format, occupancy grid, Gaussian model, training loop, GauSS-MI reliability, candidate viewpoints, metrics | NumPy; PyTorch + gsplat for anything that renders |
| `gs_explore/offline/` | `export` (bag + GLIM dump → run package), `align` (ICP to the held-out session), `retrain` (fixed budget + evaluation; the NRP Job) | `export`/`align`: no PyTorch, no GPU |
| `gs_explore/online/` | The planning session (one stop-and-go cycle per call) and the transport interface. `ReplayTransport` replays a recorded run; the rover↔NRP bridge is not built yet | GPU |
| `config/` | `online.yaml`, `offline.yaml`; loading is strict (unknown keys are errors) | |
| `test/` | 37 tests on a synthetic room and synthetic rover bag | CPU only |

Commands (`gs-explore` after `pip install`, or `python -m gs_explore` anywhere):

```
export   sensor bag + GLIM dump -> run package            (any machine; no ROS needed)
align    ICP a run's map to the held-out session's map    (any machine)
retrain  fixed-budget training + evaluation of one run    (GPU; the NRP Job command)
replay   run the online planner open-loop over a run       (GPU)
```

Exit codes: 0 success (or already done), 1 error, 2 invalid config or arguments, 3 training wall-clock limit hit.

## Step 2: record, then export

**1. Record on the rover.** Bring the stack up with the OAK-D at 5 Hz and its color undistortion on (the default), then `scripts/record.sh`. Start everything before recording so `/tf_static` is captured. Record one held-out pass of the same room as well (design §7.1).

**2. Run GLIM offline on the bag.** Do this in the Jetson's dev container, where GLIM is installed ([docs/glim.md](../../../docs/glim.md) §4):

```bash
ros2 run robot_slam glim_config --mode gpu --out ~/glim_cfg
ros2 run glim_ros glim_rosbag bags/<bag> --ros-args \
    -p config_path:=$HOME/glim_cfg -p dump_path:=$PWD/bags/<bag>_glim -p auto_quit:=true
```

**3. Export (laptop or Jetson; no GPU, no PyTorch).** Copy the bag and the GLIM dump over, then:

```bash
python3 -m venv ~/gsx && source ~/gsx/bin/activate
pip install -e "ros2_ws_offboard/src/gs_explore[export]"
python -m gs_explore export --config ros2_ws_offboard/src/gs_explore/config/offline.yaml \
    --bag bags/<bag> --glim-dump bags/<bag>_glim --runs-root runs \
    --run-id <date>_<arm>_<nn> --arm teleop --session <date>
```

Export refuses bags it can't use correctly, with a message saying why:
- **No camera_info / non-zero distortion:** the bag predates the OAK-D fix, or `rgb_undistort` was off.
- **Image size differs from camera_info:** depth isn't aligned to color.
- **No `/tf_static`:** recording started before the stack.

Without `start`/`end` on `/mission/control` (a teleop bag), the whole bag is the exploration window. Frames more than 0.15 s from a GLIM pose are dropped and counted in `manifest.yaml`.

**4. Check the package.** `manifest.yaml` lists frames paired versus exported. `map.ply` (GLIM-posed LiDAR) and the frames can be opened in any point-cloud viewer.

**5. Align and retrain (later).**

```bash
python -m gs_explore align --config .../offline.yaml --run runs/<run> --reference runs/<heldout>
scripts/nrp_retrain.sh <run> --heldout <heldout> --dry-run      # then without --dry-run
```

## Tests

```bash
pip install -e ".[export,test]" torch --index-url https://download.pytorch.org/whl/cpu   # CPU torch is enough
python -m pytest test/
```

The tests never call gsplat: it needs CUDA, even on its PyTorch reference path. `test/conftest.py` provides a CPU stand-in renderer. Like gsplat's, its output is linear in per-Gaussian colors and differentiable, which is all the trainer, pose refinement and GauSS-MI math depend on.

## Verified vs not yet

| | Status |
|---|---|
| Config, geometry, keyframe rule, run package, occupancy/path distances, export (synthetic rover bag), ICP | Tested here (CPU) |
| Trainer loop, appending Gaussians, checkpoint resume, determinism, retrain outputs/idempotency/timeout, replay session | Tested here with the stand-in renderer |
| GauSS-MI update and information | Tested against a brute-force computation of the same formulas |
| **Real gsplat rendering, MCMC/default densification, LPIPS, image quality, speed** | **Not run yet: needs a CUDA GPU** (an NRP test Job, or a smoke test on the Jetson) |
| `Dockerfile.retrain` build | Not built yet |
| Export on a real rover bag | **Step 2** |
| GauSS-MI ranking vs the authors' reference code | Not done (design §9 step 4) |
