#!/usr/bin/env bash
# teleop_3dgs.sh — drive the rover by hand while a 3DGS map builds live on the Jetson.
#
# For checking the 3DGS pipeline before closing the loop. One command on the Jetson HOST:
#   1. the live mapper in the rover-splat image (scripts/gs_mapper.sh --live-map):
#      the planner's own mapper (onboard.yaml), no planner, no goals
#   2. in the dev container (rover-dev): scripts/teleop_glim.sh --3dgs
#      LiDAR + GLIM, OAK-D, URDF TF, keyframe_bridge (GLIM poses), keyboard teleop
#
# Watch it (RViz on a laptop with the same ROS_DOMAIN_ID, or on the Jetson display):
#   /gs_explore/render     Image: [camera | splat render | GauSS-MI uncertainty, bright = unknown]
#   /gs_explore/gaussians  PointCloud2 in glim_map (RViz fixed frame glim_map, robot_slam/rviz/glim.rviz)
#   /gs_explore/status     ros2 topic echo /gs_explore/status --field data   (keyframes, Gaussians, loss, PSNR)
# The splat is saved to /tmp/rover/live_map_<time>/map_latest.ply every minute and
# map_final.ply when you quit (q in teleop, or Ctrl+C).
# Look around it afterwards: scripts/view_splat.sh --latest (or --watch while driving).
#
# Usage:
#   scripts/teleop_3dgs.sh [--joy] [--record] [--config FILE]
#     --joy      drive with the F710 gamepad
#     --record   also record a full bag (images included) for the offline pipeline
#     --config   mapper config (default ros2_ws_offboard/src/gs_explore/config/onboard.yaml)
#
# Needs: docker/dev.sh up (rover-dev running, image rebuilt), and the rover-splat image:
#   docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/

_TAG=teleop_3dgs
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM
set -uo pipefail

CONTAINER=rover-dev
MAPPER_ARGS=(--live-map)
TELEOP_ARGS=(--3dgs)
while [ $# -gt 0 ]; do
    case "$1" in
        --joy)     TELEOP_ARGS+=(--joy); shift ;;
        --record)  TELEOP_ARGS+=(--record); shift ;;
        --config)  MAPPER_ARGS+=(--config "${2:-}"); shift 2 ;;
        -h|--help) sed -n '2,27p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)         err "Unknown flag: $1"; exit 1 ;;
    esac
done

command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" = true ] || {
    err "$CONTAINER isn't running: docker/dev.sh up"; exit 1; }

# 1. Mapper in the background. stdin from /dev/null: no TTY, so docker forwards our SIGINT
# to the node (which then saves map_final.ply). Background jobs of a script start with
# SIGINT ignored, so restore it; setsid keeps the terminal's Ctrl+C away from it, so the
# robot side stops first and the mapper last.
MAPPER_LOG="$LOG_DIR/live_mapper.log"
setsid env --default-signal=INT "$SCRIPTS_DIR/gs_mapper.sh" "${MAPPER_ARGS[@]}" < /dev/null > "$MAPPER_LOG" 2>&1 &
MAPPER_PID=$!
log "live mapper starting (log: $MAPPER_LOG)"

stop_mapper() {
    trap - EXIT INT TERM
    if kill -0 "$MAPPER_PID" 2>/dev/null; then
        log "Stopping the mapper and saving map_final.ply..."
        kill -INT "$MAPPER_PID" 2>/dev/null
        for _ in $(seq 60); do kill -0 "$MAPPER_PID" 2>/dev/null || break; sleep 1; done
        kill -TERM "$MAPPER_PID" 2>/dev/null
    fi
    grep -E "saved |nothing saved|Error|error" "$MAPPER_LOG" | tail -3
    log "Mapper output: $(sed -n 's/.*output \(\/tmp\/rover\/live_map_[0-9_]*\).*/\1/p' "$MAPPER_LOG" | head -1)"
}
trap stop_mapper EXIT INT TERM

sleep 5
kill -0 "$MAPPER_PID" 2>/dev/null || { err "mapper exited early:"; tail -20 "$MAPPER_LOG"; exit 1; }

# 2. Robot side in the dev container, teleop in the foreground.
log "Starting sensors, GLIM, OAK-D and keyframe_bridge in $CONTAINER..."
log "Watch: /gs_explore/render (Image), /gs_explore/gaussians (PointCloud2, frame glim_map), /gs_explore/status"
"$REPO_ROOT/docker/dev.sh" shell scripts/teleop_glim.sh "${TELEOP_ARGS[@]}"
