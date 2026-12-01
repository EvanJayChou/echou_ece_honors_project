#!/usr/bin/env bash
# record.sh — record raw sensor topics to an MCAP bag for offline GLIM mapping.
#
# Start the sensors first (scripts/sensors.sh, or any teleop/explore script),
# then run this in a second terminal. Ctrl+C stops and closes the bag.
#
#   /livox/lidar, /livox/imu          Mid-360 points (xfer_format 0, per-point time) + IMU
#   /oakd/color/image_raw, depth      OAK-D Pro RGB-D (~46 MB/s raw at 1280x720 @ 10 fps)
#   /oakd/*/camera_info               color/depth intrinsics (depth is aligned to color)
#   /oakd/imu, /vesc_odom             secondary IMU and wheel odometry
#   /tf, /tf_static                   static TF is latched, so start the stack before this
#
# Usage:
#   scripts/record.sh                 MCAP with zstd_fast chunk compression
#   scripts/record.sh --no-compress   plain MCAP (if the compressor can't keep up — see docs/glim.md)
#   scripts/record.sh --no-images     LiDAR/IMU/TF only (small; enough for GLIM)
#   scripts/record.sh --benchmark --arm <frontier|nbv|nbv_proxy|heldout>
#                                     benchmark sensor bag (docs/3dgs_design.md §5.1): the
#                                     topics above plus /mission/*, /exploration/*, the
#                                     planner's decision log /gs_explore/cycle and the
#                                     Nav2 navigate_to_pose action status. Named
#                                     <date>_<arm>_<nn> (nn counts up per day and arm), with
#                                     run_id and arm stored in the bag metadata.
#
# Benchmark sessions run the OAK-D at 5 fps (≈23 MB/s raw) with exposure and
# white balance locked (§7.2). Pass the camera settings to any launcher with OAKD_ARGS:
#   OAKD_ARGS="fps:=5 rgb_exposure_us:=<us> rgb_iso:=<iso> rgb_white_balance_k:=<K>" scripts/explore.sh
# The settled auto values are logged by oakd_publisher once a second ("auto color: ...").
#
# Bags go to $BAG_DIR (default: <repo>/bags), named rover_<date>_<time> (or
# <date>_<arm>_<nn> with --benchmark).

_TAG=record
source "$(dirname "$0")/common.sh"

BAG_DIR="${BAG_DIR:-$REPO_ROOT/bags}"
PRESET=zstd_fast
USE_IMAGES=true
BENCHMARK=false
ARM=""
while [ $# -gt 0 ]; do
    case "$1" in
        --no-compress) PRESET=none ;;
        --no-images)   USE_IMAGES=false ;;
        --benchmark)   BENCHMARK=true ;;
        --arm)         ARM="${2:-}"; shift ;;
        --arm=*)       ARM="${1#--arm=}" ;;
        *) err "Unknown flag: $1  (valid: --no-compress, --no-images, --benchmark, --arm <arm>)"; exit 1 ;;
    esac
    shift
done

TOPICS=(/livox/lidar /livox/imu /oakd/imu /vesc_odom /tf /tf_static)
if [ "$USE_IMAGES" = true ]; then
    TOPICS+=(/oakd/color/image_raw /oakd/depth/image_raw /oakd/color/camera_info /oakd/depth/camera_info)
fi
EXTRA=()

if [ "$BENCHMARK" = true ]; then
    case "$ARM" in
        frontier|nbv|nbv_proxy|heldout) ;;
        *) err "--benchmark needs --arm frontier|nbv|nbv_proxy|heldout (got '${ARM}')"; exit 1 ;;
    esac
    if [ "$USE_IMAGES" = false ]; then
        err "--benchmark records the RGB-D training frames; don't combine it with --no-images"
        exit 1
    fi
    # Mission timing and goal outcomes. These topics may not exist yet when the
    # recorder starts (explorer_node); rosbag2 subscribes once they appear.
    # The action status topic is "hidden" (_action), so it needs --include-hidden-topics;
    # the regex keeps every other hidden topic out.
    TOPICS+=(/mission/control /mission/state
             /exploration/status /exploration/viewpoint_goal /gs_explore/cycle
             /navigate_to_pose/_action/status)
    EXTRA+=(--regex '^/exploration/' --include-hidden-topics)
fi

source_ws "$ONBOARD_WS"
check_topic /livox/lidar 5 "/livox/lidar publishing" "/livox/lidar not detected — start the sensors first (scripts/sensors.sh)"
check_topic /livox/imu 5 "/livox/imu publishing" "/livox/imu not detected"
if [ "$BENCHMARK" = true ]; then
    # camera_info is published with every color frame; `ros2 topic hz` on the
    # 2.7 MB image itself often fails to report within the timeout.
    check_topic /oakd/color/camera_info 5 "OAK-D RGB-D publishing (/oakd/color/camera_info)" \
        "/oakd/color/camera_info not detected — a benchmark bag without images is useless"
fi

mkdir -p "$BAG_DIR"
if [ "$BENCHMARK" = true ]; then
    DAY=$(date +%Y%m%d)
    NN=1
    while [ -e "$BAG_DIR/${DAY}_${ARM}_$(printf %02d "$NN")" ]; do NN=$((NN + 1)); done
    RUN_ID="${DAY}_${ARM}_$(printf %02d "$NN")"
    OUT="$BAG_DIR/$RUN_ID"
    EXTRA+=(--custom-data "run_id=$RUN_ID" "arm=$ARM" "profile=benchmark")
    warn "Benchmark bag: check the OAK-D runs at fps:=5 with exposure/white balance locked (OAKD_ARGS)"
else
    OUT="$BAG_DIR/rover_$(date +%Y%m%d_%H%M%S)"
fi
log "Recording ${#TOPICS[@]} topics to $OUT  (storage preset: $PRESET)"
log "Ctrl+C to stop. Afterwards: ros2 bag info $OUT"
# exec, not start_bg: ros2 bag record gets Ctrl+C (or teleop_glim.sh's SIGINT)
# directly and closes the MCAP cleanly; common.sh's 2 s SIGKILL fallback could
# truncate a large bag.
exec ros2 bag record -s mcap --storage-preset-profile "$PRESET" -o "$OUT" \
    "${EXTRA[@]}" --topics "${TOPICS[@]}"
