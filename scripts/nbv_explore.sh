#!/usr/bin/env bash
# nbv_explore.sh — uncertainty-guided exploration (arm C), all on the Jetson.
#
# Runs inside the dev container, like explore.sh: sensors, EKF, slam_toolbox, Nav2, GLIM
# (+ tree_bridge: map -> glim_map), keyframe_bridge (GLIM-posed RGB-D keyframes), and the
# next-best-view planner (gs_explore explorer_node), which sends goals to Nav2.
# Design: docs/3dgs_design.md §4.
#
# Planner variants:
#   default    GauSS-MI on a small live splat (config onboard.yaml). It needs PyTorch +
#              gsplat, which live in the rover-splat image, so this script starts
#              everything else and tells you to run scripts/gs_mapper.sh on the HOST.
#   --proxy    per-voxel view-count proxy (onboard_proxy.yaml): no GPU, runs right here.
#              The fallback if the splat can't keep up or doesn't fit in memory.
#   --shadow   frontier arm: frontier_explorer drives, the planner only scores and logs
#              (with --proxy it runs here; otherwise pass --shadow to gs_mapper.sh too).
#
# Start / stop exploring (both explorers listen):
#   ros2 topic pub --once /mission/control std_msgs/msg/String "data: start"
#   ros2 topic pub --once /mission/control std_msgs/msg/String "data: end"
# Record the benchmark bag in another shell: scripts/record.sh --benchmark --arm <arm>
#
# Usage:
#   scripts/nbv_explore.sh [--proxy] [--shadow] [--auto-start] [--rviz]
# Environment: PLANNER_CONFIG overrides the planner config (path inside the repo).

_TAG=nbv
source "$(dirname "$0")/common.sh"

USE_PROXY=false
SHADOW=false
AUTO_START=false
USE_RVIZ=false
for arg in "$@"; do
    case "$arg" in
        --proxy)      USE_PROXY=true ;;
        --shadow)     SHADOW=true ;;
        --auto-start) AUTO_START=true ;;
        --rviz)       USE_RVIZ=true ;;
        -h|--help)    sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) err "Unknown flag: $arg  (valid: --proxy, --shadow, --auto-start, --rviz)"; exit 1 ;;
    esac
done
PKG="$OFFBOARD_WS/src/gs_explore"
if [ "$USE_PROXY" = true ]; then
    PLANNER_CONFIG="${PLANNER_CONFIG:-$PKG/config/onboard_proxy.yaml}"
else
    PLANNER_CONFIG="${PLANNER_CONFIG:-$PKG/config/onboard.yaml}"
fi
[ -f "$PLANNER_CONFIG" ] || { err "planner config not found: $PLANNER_CONFIG"; exit 1; }

log "Preflight..."
check_power_mode
check_lidar
check_oakd
resolve_vesc_port
source_ws "$ONBOARD_WS"

start_lidar
start_oakd
start_vesc
sleep 3
# frontier_explorer only drives in shadow mode (frontier arm).
start_onboard use_slam:=true use_nav2:=true use_explorer:="$SHADOW" \
    explorer_auto_start:="$AUTO_START" use_rviz:="$USE_RVIZ"
start_bg glim ros2 launch robot_slam glim.launch.py
log "GLIM + tree_bridge started (map -> glim_map); log: $LOG_DIR/glim.log"

sleep 8
check_topic /scan_fixed 5 "/scan_fixed publishing" "/scan_fixed missing — see $LOG_DIR/lidar.log and $LOG_DIR/onboard.log"
check_topic /odometry/filtered 5 "EKF /odometry/filtered publishing" "EKF output missing — see $LOG_DIR/onboard.log"
check_topic /glim_ros/odom 10 "GLIM odometry publishing" "GLIM not publishing — see $LOG_DIR/glim.log"
KEYFRAME_POSE_SOURCE=glim start_keyframes

PLANNER_ARGS=(--config "$PLANNER_CONFIG" --out "$LOG_DIR/planner_$(date +%Y%m%d_%H%M%S)")
[ "$SHADOW" = true ] && PLANNER_ARGS+=(--shadow)
[ "$AUTO_START" = true ] && [ "$SHADOW" = false ] && PLANNER_ARGS+=(--auto-start)

echo ""
if [ "$USE_PROXY" = true ]; then
    PYTHONPATH="$PKG${PYTHONPATH:+:$PYTHONPATH}" start_bg planner \
        python3 -m gs_explore.ros.explorer_node "${PLANNER_ARGS[@]}"
    ok "view-count planner running here (${PLANNER_CONFIG#"$REPO_ROOT"/})"
else
    HOST_FLAGS=""
    [ "$SHADOW" = true ] && HOST_FLAGS+=" --shadow"
    [ "$AUTO_START" = true ] && [ "$SHADOW" = false ] && HOST_FLAGS+=" --auto-start"
    warn "The GauSS-MI planner runs in the rover-splat image. On the Jetson HOST:"
    warn "  scripts/gs_mapper.sh$HOST_FLAGS"
fi
if [ "$AUTO_START" = false ]; then
    log "Start:       ros2 topic pub --once /mission/control std_msgs/msg/String \"data: start\""
fi
log "Stop:        ros2 topic pub --once /mission/control std_msgs/msg/String \"data: end\""
log "Decisions:   ros2 topic echo /gs_explore/cycle --field data   (one JSON per cycle)"
warn "Keep a hand on the power switch — keyboard teleop does not override Nav2 here."
log "Ctrl+C to stop all onboard nodes."
wait
