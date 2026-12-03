#!/usr/bin/env bash
# view_splat.sh — look around a 3DGS map in a web browser, rendered on the Jetson's GPU.
#
# Run on the Jetson HOST. It starts the viewer (python -m gs_explore view) in the
# rover-splat image; gsplat renders every frame here, and the browser only shows the
# images, so open it on the Jetson's screen or on any laptop on the same network:
#   http://localhost:8080        (on the Jetson)
#   http://<jetson-ip>:8080      (elsewhere)
# Drag to orbit, scroll to zoom, right-drag to pan. Panel: RGB / depth / opacity, resolution,
# min opacity (hides floaters), reset view.
#
# Usage:
#   scripts/view_splat.sh <ply | dir> [--watch] [--port N] [--max-res N]
#     <ply | dir>  a .ply, or a directory holding map_final.ply / point_cloud.ply /
#                  map_latest.ply (e.g. /tmp/rover/live_map_<time>, splats/<run>)
#                  inside this checkout or under /tmp/rover
#     --watch      reload when the file changes: point it at a live run's directory
#                  (map_latest.ply is rewritten every minute)
#   scripts/view_splat.sh --latest [--watch]      # the newest /tmp/rover/live_map_* directory
#
# Can run next to teleop_3dgs.sh, but it shares the GPU and memory with the mapper.
# Needs the rover-splat image with viser (rebuild once; only the last layer is new):
#   docker build -f docker/Dockerfile.splat -t rover-splat:latest docker/

_TAG=view_splat
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM
set -euo pipefail

SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"
PKG_REL=ros2_ws_offboard/src/gs_explore
TARGET="" PORT=8080 VIEW_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --watch)   VIEW_ARGS+=(--watch); shift ;;
        --port)    PORT="${2:-}"; shift 2 ;;
        --max-res) VIEW_ARGS+=(--max-res "${2:-}"); shift 2 ;;
        --latest)  TARGET="$(ls -1dt /tmp/rover/live_map_* 2>/dev/null | head -1)"
                   [ -n "$TARGET" ] || { err "no /tmp/rover/live_map_* directory"; exit 1; }; shift ;;
        -h|--help) sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        -*)        err "Unknown flag: $1"; exit 1 ;;
        *)         [ -z "$TARGET" ] || { err "Only one map allowed"; exit 1; }; TARGET="$1"; shift ;;
    esac
done
[ -n "$TARGET" ] || { err "Missing <ply | dir> (or --latest)"; exit 1; }

command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1 || {
    err "image $SPLAT_IMAGE not found: docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"; exit 1; }
docker run --rm "$SPLAT_IMAGE" python -c "import viser" 2>/dev/null || {
    err "$SPLAT_IMAGE has no viser. Rebuild it (the gsplat compile is cached; only the viewer layer is new):"
    err "  docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"; exit 1; }

ABS="$(realpath -m "$TARGET")"
[ -e "$ABS" ] || { err "not found: $TARGET"; exit 1; }
case "$ABS" in
    "$REPO_ROOT"/*) IN="/work/${ABS#"$REPO_ROOT"/}" ;;
    /tmp/rover/*)   IN="$ABS" ;;
    *) err "the map must be inside $REPO_ROOT or under /tmp/rover (mounted into the container)"; exit 1 ;;
esac

envval() { if [ -f "$REPO_ROOT/docker/.env" ]; then sed -n "s/^$1=//p" "$REPO_ROOT/docker/.env" | tail -1; fi; }
RENDER_GID="${RENDER_GID:-$(envval RENDER_GID)}"
RENDER_GID="${RENDER_GID:-993}"
mkdir -p /tmp/rover
TTY=(); [ -t 0 ] && TTY=(-it)
IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
log "Viewer for ${TARGET}: open http://localhost:$PORT here, or http://${IP:-<jetson-ip>}:$PORT from a laptop. Ctrl+C to quit."
exec docker run --rm --init "${TTY[@]}" --runtime nvidia --ipc host -p "$PORT:$PORT" \
    --user "$(id -u):$(id -g)" --group-add "$RENDER_GID" -e HOME=/tmp \
    -e PYTHONPATH="/work/$PKG_REL" \
    -v "$REPO_ROOT:/work" -v /tmp/rover:/tmp/rover -w /work "$SPLAT_IMAGE" \
    python -m gs_explore view "$IN" --port "$PORT" "${VIEW_ARGS[@]}"
