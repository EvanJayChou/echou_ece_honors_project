# gs_explore

The off-board 3D Gaussian Splatting package: a gsplat-based mapper, GauSS-MI-style per-Gaussian reliability and next-best-view scoring, and the offline pipeline that produces every benchmark metric. Design: [docs/3dgs_design.md](../../../docs/3dgs_design.md).

## What's in it

| Path | What | Needs |
|---|---|---|
| `gs_explore/core/` | Config schema, geometry, the shared keyframe rule, run-package format, occupancy grid, Gaussian model, training loop, GauSS-MI reliability, candidate viewpoints, metrics | NumPy; PyTorch + gsplat for anything that renders |
| `gs_explore/offline/` | `export` (bag + GLIM dump → run package), `align` (ICP to the held-out session), `retrain` (fixed budget + evaluation; the NRP Job) | `export`/`align`: no PyTorch, no GPU |
| `gs_explore/online/` | The planning session (one stop-and-go cycle per call) and the transport interface. `ReplayTransport` replays a recorded run; the rover↔NRP bridge is not built yet | GPU |
| `config/` | `online.yaml`, `offline.yaml` (the benchmark), `jetson.yaml` (splats on the Jetson); loading is strict (unknown keys are errors) | |
| `test/` | 42 tests on a synthetic room and synthetic rover bag | CPU only |

Commands (`gs-explore` after `pip install`, or `python -m gs_explore` anywhere):

```
export   sensor bag + GLIM dump -> run package            (any machine; no ROS needed)
align    ICP a run's map to the held-out session's map    (any machine)
retrain  fixed-budget training + evaluation of one run    (GPU; the NRP Job command)
train    build a splat from one run, resumable           (GPU; e.g. on the Jetson)
selftest synthetic scene through gsplat + the trainer     (GPU; "does this device work?")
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

## Building a splat on the Jetson (offline)

The Orin Nano's GPU can train a splat from a recorded bag. It's slow and not real time, but needs no network or NRP. One command, run on the Jetson **host** with the robot stack stopped:

```bash
docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/   # once; long compile
scripts/splat_from_bag.sh --selftest                                    # does gsplat work here? how fast?
scripts/splat_from_bag.sh bags/<bag>                                    # GLIM -> export -> train
```

Outputs: `bags/<bag>_glim/` (GLIM poses), `runs/<bag>/` (run package) and `splats/<bag>/`. The last holds `point_cloud.ply` (standard 3DGS PLY, viewable in common splat viewers), `renders/` (ground truth | render for held-back frames) and `metrics.json`. Steps that already finished are skipped on a re-run, and training resumes from its checkpoint, so an interrupted run (or exit code 3, the time limit) just needs the same command again.

- **Config:** `config/jetson.yaml`: 640×360 training images, SH degree 1, at most 400k Gaussians, 10k iterations. These are first guesses for 8 GB of shared memory. Run `--selftest` first and scale `train.iters` (or `--iters`) to the iterations per second it reports.
- **Image:** `docker/Dockerfile.splat` is NGC PyTorch 26.05 (CUDA 13.2.1, not above the host's 13.2.2) plus gsplat compiled for the Orin's sm_87. Only dependencies are in it; the code is mounted from this checkout, so edits need no rebuild.
- **Not a benchmark.** The PSNR in `metrics.json` comes from frames of the same run at their GLIM poses: a sanity check. Benchmark numbers come only from `retrain` with `offline.yaml` on NRP.

Not yet run on the Jetson: the image build (gsplat 1.5.3 against CUDA 13.2 is untested), the self-test, and real training speed.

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
