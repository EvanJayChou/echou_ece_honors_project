#!/usr/bin/env bash
# splat_from_bag.sh — build a 3D Gaussian Splat from a recorded bag, on the Jetson.
#
# Offline, not real time. Run on the Jetson HOST (it starts containers), with the robot
# stack stopped: GLIM and splat training each need most of the 8 GB shared memory.
#
#   1. GLIM re-run on the bag's LiDAR + IMU -> camera poses   (rover:jazzy image)
#   2. export: bag + GLIM trajectory -> run package            (rover-splat image)
#   3. train:  run package -> splat (resumable)                (rover-splat image)
#
# Usage:
#   scripts/splat_from_bag.sh <bag> [--run-id ID] [--iters N] [--config FILE] [--force]
#   scripts/splat_from_bag.sh <bag> --glim-only            # step 1 only (before scripts/nrp_batch.sh)
#   scripts/splat_from_bag.sh --selftest [--config FILE]   # GPU check: does gsplat work here?
#
#   <bag>        bag directory (or .mcap) inside this checkout, e.g. bags/rover_20261201_1530
#   --run-id     name for the run package and splat (default: the bag's name)
#   --iters      override train.iters
#   --config     gs_explore config (default: ros2_ws_offboard/src/gs_explore/config/jetson.yaml)
#   --force      skip the free-memory check
#
# The bag must contain /livox/lidar, /livox/imu, /oakd/{color,depth}/image_raw,
# /oakd/color/camera_info and /tf_static (scripts/record.sh, recorded with the
# OAK-D fix). Outputs, all git-ignored:
#   bags/<name>_glim/     GLIM dump (traj_lidar.txt)
#   runs/<run_id>/        run package (frames + GLIM poses + LiDAR map)
#   splats/<run_id>/      point_cloud.ply, renders/ (truth | render), metrics.json
# Interrupted or out of time (exit 3)? Re-run the same command: each step that finished
# is skipped, and training resumes from its last checkpoint.
#
# Images (build once on the Jetson):
#   docker compose -f docker/compose.yaml build                         # rover:jazzy
#   docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/
# Override with ROVER_IMAGE / SPLAT_IMAGE.

_TAG=splat
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM   # common.sh's node-cleanup trap; this script starts no ROS nodes
set -euo pipefail

ROVER_IMAGE="${ROVER_IMAGE:-rover:jazzy}"
SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"
PKG_REL=ros2_ws_offboard/src/gs_explore
CONFIG="$PKG_REL/config/jetson.yaml"
MIN_FREE_MB=5000

usage() { sed -n '2,33p' "$0" | sed 's/^# \{0,1\}//'; }

BAG="" RUN_ID="" ITERS="" FORCE=false SELFTEST=false GLIM_ONLY=false
while [ $# -gt 0 ]; do
    case "$1" in
        --run-id)   RUN_ID="${2:-}"; shift 2 ;;
        --iters)    ITERS="${2:-}"; shift 2 ;;
        --config)   CONFIG="${2:-}"; shift 2 ;;
        --force)    FORCE=true; shift ;;
        --selftest) SELFTEST=true; shift ;;
        --glim-only) GLIM_ONLY=true; shift ;;
        -h|--help)  usage; exit 0 ;;
        -*)         err "Unknown flag: $1"; usage; exit 1 ;;
        *)          [ -z "$BAG" ] || { err "Only one bag allowed"; exit 1; }; BAG="$1"; shift ;;
    esac
done

# ── checks ─────────────────────────────────────────────────────────────────────
command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
[ "$GLIM_ONLY" = true ] || docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1 || {
    err "image $SPLAT_IMAGE not found. Build it on the Jetson:"
    err "  docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"
    exit 1; }
CONFIG_ABS="$(cd "$REPO_ROOT" && realpath -m "$CONFIG")"
[ -f "$CONFIG_ABS" ] || { err "config not found: $CONFIG"; exit 1; }
case "$CONFIG_ABS" in "$REPO_ROOT"/*) ;; *) err "config must be inside $REPO_ROOT"; exit 1 ;; esac
CONFIG_IN="/work/${CONFIG_ABS#"$REPO_ROOT"/}"

if [ "$FORCE" = false ]; then
    free_mb=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
    if [ "$free_mb" -lt "$MIN_FREE_MB" ]; then
        err "only ${free_mb} MB available (want >= ${MIN_FREE_MB} MB)."
        err "Stop the robot stack and other containers (docker ps), or pass --force."
        exit 1
    fi
    log "Available memory: ${free_mb} MB"
fi

RENDER_GID="${RENDER_GID:-}"
if [ -z "$RENDER_GID" ] && [ -f "$REPO_ROOT/docker/.env" ]; then
    RENDER_GID=$(sed -n 's/^RENDER_GID=//p' "$REPO_ROOT/docker/.env" | tail -1)
fi
RENDER_GID="${RENDER_GID:-993}"
TTY=(); [ -t 0 ] && TTY=(-it)

# Runs gs_explore in the splat image as you (files stay yours), with the GPU.
splat_run() {
    docker run --rm --init "${TTY[@]}" --runtime nvidia --ipc host \
        --user "$(id -u):$(id -g)" --group-add "$RENDER_GID" -e HOME=/tmp \
        -v "$REPO_ROOT:/work" -w /work -e PYTHONPATH="/work/$PKG_REL" \
        "$SPLAT_IMAGE" python -m gs_explore "$@"
}

if [ "$SELFTEST" = true ]; then
    log "GPU self-test in $SPLAT_IMAGE (config ${CONFIG})"
    splat_run selftest --config "$CONFIG_IN"
    exit $?
fi

[ -n "$BAG" ] || { err "Missing <bag>"; usage; exit 1; }
BAG_ABS="$(realpath -m "$BAG")"
[ -e "$BAG_ABS" ] || { err "bag not found: $BAG"; exit 1; }
case "$BAG_ABS" in "$REPO_ROOT"/*) ;; *) err "bag must be inside $REPO_ROOT (e.g. bags/) so the containers can see it"; exit 1 ;; esac
BAG_REL="${BAG_ABS#"$REPO_ROOT"/}"
NAME="$(basename "${BAG_ABS%.mcap}")"
RUN_ID="${RUN_ID:-$NAME}"
[[ "$RUN_ID" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || { err "bad run id '$RUN_ID'"; exit 1; }
DUMP_REL="$(dirname "$BAG_REL")/${NAME}_glim"
RUN_REL="runs/$RUN_ID"
SPLAT_REL="splats/$RUN_ID"
mkdir -p "$REPO_ROOT/runs" "$REPO_ROOT/splats"

# ── 1. GLIM ────────────────────────────────────────────────────────────────────
if [ -f "$REPO_ROOT/$DUMP_REL/traj_lidar.txt" ]; then
    ok "GLIM dump exists: $DUMP_REL (delete it to re-run GLIM)"
else
    docker image inspect "$ROVER_IMAGE" >/dev/null 2>&1 || {
        err "image $ROVER_IMAGE not found: docker compose -f docker/compose.yaml build"; exit 1; }
    log "1/3 GLIM on $BAG_REL -> $DUMP_REL"
    docker run --rm --init "${TTY[@]}" --runtime nvidia --ipc host --network none \
        -v "$REPO_ROOT:/work" "$ROVER_IMAGE" bash -c "
            set -e
            ros2 run robot_slam glim_config --mode gpu --out /tmp/glim_cfg >/dev/null
            ros2 run glim_ros glim_rosbag '/work/$BAG_REL' --ros-args \
                -p config_path:=/tmp/glim_cfg -p dump_path:='/work/$DUMP_REL' -p auto_quit:=true
            chown -R $(id -u):$(id -g) '/work/$DUMP_REL'"
    [ -f "$REPO_ROOT/$DUMP_REL/traj_lidar.txt" ] || { err "GLIM wrote no traj_lidar.txt"; exit 1; }
    ok "GLIM done"
fi
[ "$GLIM_ONLY" = true ] && exit 0

# ── 2. export ──────────────────────────────────────────────────────────────────
if [ -f "$REPO_ROOT/$RUN_REL/manifest.yaml" ]; then
    ok "run package exists: $RUN_REL (delete it to re-export)"
else
    log "2/3 export -> $RUN_REL"
    splat_run export --config "$CONFIG_IN" --bag "/work/$BAG_REL" --glim-dump "/work/$DUMP_REL" \
        --runs-root /work/runs --run-id "$RUN_ID" --arm teleop --session "$NAME"
    ok "exported"
fi

# ── 3. train ───────────────────────────────────────────────────────────────────
log "3/3 train -> $SPLAT_REL (resumes from its checkpoint if present)"
set +e
splat_run train --config "$CONFIG_IN" --run "/work/$RUN_REL" --out "/work/$SPLAT_REL" \
    ${ITERS:+--iters "$ITERS"}
rc=$?
set -e
case $rc in
    0) ok "splat: $SPLAT_REL/point_cloud.ply  (truth | render images in $SPLAT_REL/renders/)" ;;
    3) warn "wall-clock limit reached; checkpoint kept. Re-run the same command to continue." ;;
    *) err "training failed (exit $rc)" ;;
esac
exit $rc
