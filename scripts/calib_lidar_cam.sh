#!/usr/bin/env bash
# calib_lidar_cam.sh — OAK-D ↔ Mid-360 extrinsic calibration with koide3's
# direct_visual_lidar_calibration (dvlc), in the rover-calib image
# (docker/Dockerfile.calib). Run on the Jetson HOST (it starts containers).
# The bags come from scripts/calib_record.sh (inside the dev container).
#
#   scripts/calib_lidar_cam.sh build                 build rover-calib:jazzy (~1–2 h, once)
#   scripts/calib_lidar_cam.sh all bags/calib_<ts>   preprocess + guess + calibrate + result
#
# Steps (each skips work already done; results in <bags>/dvlc/):
#   preprocess DIR   dense LiDAR cloud + camera image per placement, calib.json
#   guess DIR        initial guess = URDF extrinsic corrected by the estimate from
#                    rover_20261203_184208_hq (pitch +10°, yaw −4°, optical frame).
#                    --nominal: plain URDF. --manual: dvlc's point-picking GUI (needs a display)
#   calibrate DIR    NID registration, headless (Xvfb); log in dvlc/calibrate.log
#   result DIR       T_lidar_camera, change vs the URDF, the oakd_joint <origin> to use
#   view DIR         dvlc's viewer: LiDAR intensities over the image (needs a display:
#                    the Jetson's desktop, or ssh -X)
#
# Options: --force (redo the step), CALIB_IMAGE=... to use another image.
# Nothing here edits the URDF: `result` prints the line to paste.

_TAG=calib
source "$(dirname "$0")/common.sh"

CALIB_IMAGE="${CALIB_IMAGE:-rover-calib:jazzy}"
STEP="${1:-}"; shift || true
DIR=""
FORCE=false
GUESS=estimate
while [ $# -gt 0 ]; do
    case "$1" in
        --force)   FORCE=true ;;
        --nominal) GUESS=nominal ;;
        --manual)  GUESS=manual ;;
        -h|--help) sed -n 2,24p "$0"; exit 0 ;;
        -*) err "Unknown flag: $1"; exit 1 ;;
        *) DIR="$1" ;;
    esac
    shift
done

case "$STEP" in
    build|preprocess|guess|calibrate|result|view|all) ;;
    ""|-h|--help) sed -n 2,24p "$0"; exit 0 ;;
    *) err "unknown step '$STEP' (build|preprocess|guess|calibrate|result|view|all)"; exit 1 ;;
esac
command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }

if [ "$STEP" = build ]; then
    log "Building $CALIB_IMAGE from docker/Dockerfile.calib (GTSAM + Ceres + Iridescence + dvlc; ~1–2 h on the Orin Nano)"
    log "log: $LOG_DIR/calib_build.log"
    docker build -f "$REPO_ROOT/docker/Dockerfile.calib" -t "$CALIB_IMAGE" "$REPO_ROOT/docker" \
        2>&1 | tee "$LOG_DIR/calib_build.log"
    [ "${PIPESTATUS[0]}" -eq 0 ] || { err "build failed; the end of $LOG_DIR/calib_build.log is above"; exit 1; }
    ok "built $CALIB_IMAGE (dvlc commit: $(docker run --rm "$CALIB_IMAGE" cat /opt/dvlc_ws/DVLC_COMMIT))"
    exit 0
fi

[ -n "$DIR" ] || { err "give the bag directory, e.g. bags/calib_20261213_120000"; exit 1; }
ABS="$(cd "$DIR" 2>/dev/null && pwd)" || { err "no directory $DIR"; exit 1; }
case "$ABS" in
    "$REPO_ROOT"/*) REL="${ABS#"$REPO_ROOT"/}" ;;
    *) err "the bags must be inside $REPO_ROOT (it is what gets mounted)"; exit 1 ;;
esac
OUT_REL="$REL/dvlc"
OUT="$REPO_ROOT/$OUT_REL"
CALIB_JSON="$OUT/calib.json"
docker image inspect "$CALIB_IMAGE" >/dev/null 2>&1 \
    || { err "no image $CALIB_IMAGE: run  scripts/calib_lidar_cam.sh build  first"; exit 1; }

# in_calib [--gui] <command...>: run in the image as you, repo at /work
in_calib() {
    local -a gui=()
    if [ "$1" = --gui ]; then
        shift
        [ -n "${DISPLAY:-}" ] || { err "no DISPLAY: use the Jetson's desktop or ssh -X"; exit 1; }
        gui=(--net host -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
        local xa="${XAUTHORITY:-$HOME/.Xauthority}"
        [ -f "$xa" ] && gui+=(-v "$xa:/tmp/.Xauthority:ro" -e XAUTHORITY=/tmp/.Xauthority)
    fi
    docker run --rm --init "${gui[@]}" --user "$(id -u):$(id -g)" \
        -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros_log -v "$REPO_ROOT:/work" -w /work \
        "$CALIB_IMAGE" "$@"
}

do_preprocess() {
    if [ -f "$CALIB_JSON" ] && [ "$FORCE" = false ]; then ok "preprocess: already done ($OUT_REL)"; return; fi
    local n; n=$(find "$ABS" -mindepth 2 -maxdepth 2 -name metadata.yaml | wc -l)
    [ "$n" -gt 0 ] || { err "no bags (*/metadata.yaml) in $REL"; exit 1; }
    [ "$n" -lt 3 ] && warn "only $n placement(s); 6–8 constrain the result much better"
    mkdir -p "$OUT"
    log "preprocess: $n placement(s) -> $OUT_REL  (log: $OUT_REL/preprocess.log)"
    in_calib ros2 run direct_visual_lidar_calibration preprocess "/work/$REL" "/work/$OUT_REL" \
        --image_topic /oakd/color/image_raw --points_topic /livox/lidar \
        --camera_info_topic /oakd/color/camera_info > "$OUT/preprocess.log" 2>&1 \
        || { tail -30 "$OUT/preprocess.log"; err "preprocess failed"; exit 1; }
    [ -f "$CALIB_JSON" ] || { tail -30 "$OUT/preprocess.log"; err "preprocess wrote no calib.json"; exit 1; }
    ok "preprocess: $(ls "$OUT"/*.ply 2>/dev/null | wc -l) cloud(s); check the *_lidar_intensities.png look like the scene"
}

do_guess() {
    [ -f "$CALIB_JSON" ] || { err "run preprocess first"; exit 1; }
    local -a f=(); [ "$FORCE" = true ] && f=(--force)
    case "$GUESS" in
        manual)
            log "guess: dvlc's manual GUI. Pick matching points in the image and the cloud, then Save."
            in_calib --gui ros2 run direct_visual_lidar_calibration initial_guess_manual "/work/$OUT_REL" ;;
        nominal)  python3 "$SCRIPTS_DIR/calib_tools.py" init-guess "$CALIB_JSON" --nominal "${f[@]}" ;;
        estimate) python3 "$SCRIPTS_DIR/calib_tools.py" init-guess "$CALIB_JSON" "${f[@]}" ;;
    esac
}

do_calibrate() {
    if grep -q '"T_lidar_camera"' "$CALIB_JSON" 2>/dev/null && [ "$FORCE" = false ]; then
        ok "calibrate: already done"; return
    fi
    grep -q '"init_T_lidar_camera' "$CALIB_JSON" || { err "no initial guess: run the guess step"; exit 1; }
    log "calibrate: NID registration (headless; several minutes)  log: $OUT_REL/calibrate.log"
    in_calib xvfb-run -a -s "-screen 0 1280x1024x24" \
        ros2 run direct_visual_lidar_calibration calibrate "/work/$OUT_REL" --background --auto_quit \
        > "$OUT/calibrate.log" 2>&1 || { tail -30 "$OUT/calibrate.log"; err "calibrate failed"; exit 1; }
    grep -q '"T_lidar_camera"' "$CALIB_JSON" \
        || { tail -30 "$OUT/calibrate.log"; err "calibrate finished without writing T_lidar_camera"; exit 1; }
    ok "calibrate: done"
}

do_result() {
    python3 "$SCRIPTS_DIR/calib_tools.py" result "$CALIB_JSON" --out "$OUT/result.yaml"
}

case "$STEP" in
    preprocess) do_preprocess ;;
    guess)      do_guess ;;
    calibrate)  do_calibrate ;;
    result)     do_result ;;
    view)       in_calib --gui ros2 run direct_visual_lidar_calibration viewer "/work/$OUT_REL" ;;
    all)
        do_preprocess
        [ "$GUESS" = manual ] && [ -z "${DISPLAY:-}" ] && { err "--manual needs a display"; exit 1; }
        do_guess
        do_calibrate
        echo ""
        do_result
        echo ""
        log "Check it visually before using it:  scripts/calib_lidar_cam.sh view $REL"
        ;;
esac
