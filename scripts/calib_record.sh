#!/usr/bin/env bash
# calib_record.sh — record static LiDAR + camera bags for the OAK-D ↔ Mid-360
# extrinsic calibration (koide3 direct_visual_lidar_calibration; see
# scripts/calib_lidar_cam.sh, which processes them). Run inside the dev container
# (docker/dev.sh shell), like record.sh.
#
# One bag per placement. For each one: put the rover somewhere new, let it stand
# STILL, press Enter; it records for --seconds (default 20 s: the Mid-360's
# non-repetitive pattern needs 10–15 s to fill in a dense cloud).
#
# Good placements (aim for 6–8):
#   - 1.5–6 m from things with both shape and texture: furniture, door frames,
#     shelves, posters, boxes. Not a blank wall, not an empty corridor.
#   - The Mid-360 sees only from 7° below the horizon upward, so put the
#     interesting structure at camera height or above, not on the floor.
#   - Vary direction and distance between placements; nothing moving in view
#     (people, doors).
#
# Usage:
#   scripts/calib_record.sh                 starts the sensors if they aren't running
#   scripts/calib_record.sh --seconds 25 --out bags/calib_lab
#
# Output: bags/calib_<date>_<time>/place_01, place_02, ... (MCAP)

_TAG=calib-record
source "$(dirname "$0")/common.sh"

SECONDS_PER_BAG=20
OUT="$REPO_ROOT/bags/calib_$(date +%Y%m%d_%H%M%S)"
while [ $# -gt 0 ]; do
    case "$1" in
        --seconds) SECONDS_PER_BAG="$2"; shift ;;
        --out)     OUT="$2"; shift ;;
        -h|--help) sed -n 2,25p "$0"; exit 0 ;;
        *) err "Unknown flag: $1  (valid: --seconds N, --out DIR)"; exit 1 ;;
    esac
    shift
done

TOPICS=(/livox/lidar /oakd/color/image_raw /oakd/color/camera_info)

source_ws "$ONBOARD_WS"
if timeout --foreground 4 ros2 topic hz /livox/lidar 2>&1 | grep -q "average rate"; then
    ok "sensors already running"
else
    log "Starting the sensors..."
    check_lidar
    check_oakd
    start_lidar
    start_oakd
    sleep 10
fi
check_topic /livox/lidar 5 "/livox/lidar publishing" "/livox/lidar not detected — see $LOG_DIR/lidar.log"
check_topic /oakd/color/image_raw 5 "/oakd/color/image_raw publishing" "no OAK-D color — see $LOG_DIR/oakd.log"
check_topic /oakd/color/camera_info 5 "/oakd/color/camera_info publishing" "no camera_info — dvlc needs it"

mkdir -p "$OUT"
log "Bags go to $OUT  (${SECONDS_PER_BAG} s each)"
N=0
while true; do
    NEXT=$(printf %02d $((N + 1)))
    echo ""
    read -r -p "Placement $NEXT: park the rover, hands off, then Enter (q + Enter to finish): " ans || break
    [ "$ans" = q ] && break
    sleep 2   # let the chassis settle after you step away
    log "recording place_$NEXT ..."
    # SIGINT at the deadline so the MCAP is closed cleanly (SIGKILL 15 s later if
    # it hangs). No keyboard controls and stdin from /dev/null: under `timeout` the
    # recorder is in a background process group, and reading the terminal would
    # suspend it (SIGTTIN) forever.
    if timeout -s INT -k 15 "$((SECONDS_PER_BAG + 3))" ros2 bag record -s mcap \
            --storage-preset-profile zstd_fast --disable-keyboard-controls -o "$OUT/place_$NEXT" \
            --topics "${TOPICS[@]}" < /dev/null > "$LOG_DIR/calib_record.log" 2>&1 \
            || [ -f "$OUT/place_$NEXT/metadata.yaml" ]; then
        N=$((N + 1))
        ok "place_$NEXT done ($(du -sh "$OUT/place_$NEXT" | cut -f1))"
    else
        err "recording failed — see $LOG_DIR/calib_record.log"
    fi
done

[ "$N" -lt 3 ] && warn "only $N placements; 6–8 give a much better-constrained result"
log "Recorded $N placements in $OUT"
log "Next, on the Jetson HOST:  scripts/calib_lidar_cam.sh all ${OUT#"$REPO_ROOT"/}"
