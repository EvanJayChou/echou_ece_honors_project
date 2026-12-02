#!/usr/bin/env bash
# gs_mapper.sh — the onboard GauSS-MI next-best-view planner, in the rover-splat image.
#
# Run on the Jetson HOST (it starts a container) after scripts/nbv_explore.sh is up in the
# dev container. It joins the same ROS graph (host network, shared /dev/shm, same
# ROS_DOMAIN_ID), trains a small splat from /keyframe/*, scores candidate views with
# GauSS-MI and sends Nav2 goals. Design: docs/3dgs_design.md §4.
#
# Usage:
#   scripts/gs_mapper.sh [--config FILE] [--shadow] [--auto-start]
#   scripts/gs_mapper.sh --live-map [--config FILE]   # mapping only, no planner (teleop_3dgs.sh)
#
#   --config      planner config inside this checkout (default: .../config/onboard.yaml)
#   --shadow      score and log only (frontier arm: frontier_explorer drives)
#   --auto-start  don't wait for "start" on /mission/control
#   --live-map    run live_mapper_node instead: train the splat from /keyframe/* and publish
#                 /gs_explore/render, /gs_explore/gaussians, /gs_explore/status; no goals
#
# Output (snapshots, decisions.jsonl): /tmp/rover/planner_<time>/. Every decision is also
# published on /gs_explore/cycle, so the benchmark bag has it.
# Build the image once: docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/
# Environment: SPLAT_IMAGE, ROS_DOMAIN_ID (default: docker/.env, else 42, the dev container's).

_TAG=gs_mapper
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM   # the container is --rm; Ctrl+C reaches the node through --init
set -euo pipefail

SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"
PKG_REL=ros2_ws_offboard/src/gs_explore
CONFIG="$PKG_REL/config/onboard.yaml"
NODE_ARGS=()
MODULE=gs_explore.ros.explorer_node
OUT_NAME=planner
while [ $# -gt 0 ]; do
    case "$1" in
        --config)     CONFIG="${2:-}"; shift 2 ;;
        --shadow)     NODE_ARGS+=(--shadow); shift ;;
        --auto-start) NODE_ARGS+=(--auto-start); shift ;;
        --live-map)   MODULE=gs_explore.ros.live_mapper_node; OUT_NAME=live_map; shift ;;
        -h|--help)    sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)            err "Unknown flag: $1"; exit 1 ;;
    esac
done

command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1 || {
    err "image $SPLAT_IMAGE not found: docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"; exit 1; }
CONFIG_ABS="$(cd "$REPO_ROOT" && realpath -m "$CONFIG")"
[ -f "$CONFIG_ABS" ] || { err "config not found: $CONFIG"; exit 1; }
case "$CONFIG_ABS" in "$REPO_ROOT"/*) ;; *) err "config must be inside $REPO_ROOT"; exit 1 ;; esac

envval() { if [ -f "$REPO_ROOT/docker/.env" ]; then sed -n "s/^$1=//p" "$REPO_ROOT/docker/.env" | tail -1; fi; }
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$(envval ROS_DOMAIN_ID)}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
RENDER_GID="${RENDER_GID:-$(envval RENDER_GID)}"
RENDER_GID="${RENDER_GID:-993}"
free_mb=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
log "Available memory: ${free_mb} MB (the stack is already running)"
[ "$free_mb" -ge 2000 ] || warn "Under 2 GB free: the splat may not fit. Fallback: scripts/nbv_explore.sh --proxy"

if [ "$MODULE" = gs_explore.ros.live_mapper_node ] && [ ${#NODE_ARGS[@]} -gt 0 ]; then
    err "--shadow / --auto-start are planner options; --live-map has no planner"; exit 1
fi
OUT="/tmp/rover/${OUT_NAME}_$(date +%Y%m%d_%H%M%S)"
mkdir -p /tmp/rover
TTY=(); [ -t 0 ] && TTY=(-it)
log "$MODULE: ${CONFIG_ABS#"$REPO_ROOT"/}  ROS_DOMAIN_ID=$ROS_DOMAIN_ID  output $OUT"
exec docker run --rm --init "${TTY[@]}" --runtime nvidia --network host --ipc host \
    --user "$(id -u):$(id -g)" --group-add "$RENDER_GID" -e HOME=/tmp \
    -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -e PYTHONPATH="/work/$PKG_REL" \
    -v "$REPO_ROOT:/work" -v /tmp/rover:/tmp/rover -w /work "$SPLAT_IMAGE" \
    bash -c 'source /opt/ros/jazzy/setup.bash && exec python -m "$0" "$@"' "$MODULE" \
    --config "/work/${CONFIG_ABS#"$REPO_ROOT"/}" --out "$OUT" "${NODE_ARGS[@]}"
