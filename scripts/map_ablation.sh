#!/usr/bin/env bash
# map_ablation.sh — flatten / prune / LiDAR-depth ablation for the splat MAP, on the Jetson.
#
# Run on the Jetson HOST (it starts rover-splat containers), with the robot stack stopped.
# Unattended and re-runnable: every finished step is skipped, an interrupted arm resumes
# from its checkpoint.
#
#   scripts/map_ablation.sh [STEP] [options]
#
# Steps (default: all, in this order):
#   check      dependencies in the image, the CPU tests (test_map_options.py), the arm
#              configs, a GPU selftest with flatten (must pass), and one with flatten +
#              prune (must run; its toy scene is too small for the prune thresholds) (~5 min)
#   baseline   eval-map of the existing full-budget splat splats/<run>/ (no training):
#              where the map stands now                                       (~5 min)
#   run        the ablation: train + eval-map per arm, then results.md        (~3 h)
#   all        check, baseline, run
#   status     what is done, the last log lines, the table if there is one
#   eval DIR   eval-map of any splat directory trained on --run with --base
#
# Options:
#   --run ID         run package under runs/ (default: rover_20261203_184208_hq)
#   --base FILE      base config (default: .../config/jetson_hq.yaml, what splats/<run> used)
#   --iters N        training budget per arm (default: 7000; schedules are compressed)
#   --arms "a b"     subset of: baseline flatten prune flatten_prune flatten_prune_depth full
#   --lpips          also LPIPS (needs the lpips package in the image; off by default)
#   --background     run detached; follow with `scripts/map_ablation.sh status`
#   --force          skip the free-memory check
#
# Output, all under splats/map_ablation_<run>/ (git-ignored):
#   results.md                 the comparison table          <- read this
#   baseline_full/metrics.md   the existing 30k splat, same metrics
#   <arm>/eval/metrics.md, <arm>/eval/figures/*.png, <arm>/train/ (splat, prune_log.jsonl)
#   configs/<arm>.yaml, check.log, run.log
# Look at a splat: scripts/view_splat.sh splats/map_ablation_<run>/<arm>/train
#
# Override the image with SPLAT_IMAGE.

_TAG=map-ablation
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM   # common.sh's node-cleanup trap; this script starts no ROS nodes
set -euo pipefail

SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"
PKG_REL=ros2_ws_offboard/src/gs_explore
RUN_ID=rover_20261203_184208_hq
BASE_REL="$PKG_REL/config/jetson_hq.yaml"
ITERS=7000
ARMS="baseline flatten prune flatten_prune flatten_prune_depth"
LPIPS=false BACKGROUND=false FORCE=false
STEP=all EVAL_DIR=""
MIN_FREE_MB=5000
ORIG_ARGS=("$@")

usage() { sed -n '2,38p' "$0" | sed 's/^# \{0,1\}//'; }

case "${1:-}" in
    check|baseline|run|all|status) STEP="$1"; shift ;;
    eval) STEP=eval; EVAL_DIR="${2:-}"; shift 2 || { err "eval needs a splat directory"; exit 1; } ;;
esac
while [ $# -gt 0 ]; do
    case "$1" in
        --run)        RUN_ID="${2:-}"; shift 2 ;;
        --base)       BASE_REL="${2:-}"; shift 2 ;;
        --iters)      ITERS="${2:-}"; shift 2 ;;
        --arms)       ARMS="${2:-}"; shift 2 ;;
        --lpips)      LPIPS=true; shift ;;
        --background) BACKGROUND=true; shift ;;
        --force)      FORCE=true; shift ;;
        -h|--help)    usage; exit 0 ;;
        *)            err "Unknown argument: $1"; usage; exit 1 ;;
    esac
done

OUT_REL="splats/map_ablation_$RUN_ID"
OUT="$REPO_ROOT/$OUT_REL"
mkdir -p "$OUT"
BASE_REL="${BASE_REL#"$REPO_ROOT"/}"          # paths inside the container are repo-relative

# ── status: no containers, no checks ──────────────────────────────────────────
if [ "$STEP" = status ]; then
    if [ -f "$OUT/run.pid" ] && kill -0 "$(cat "$OUT/run.pid")" 2>/dev/null; then
        log "running in the background (pid $(cat "$OUT/run.pid")); log: $OUT_REL/run.log"
    else
        log "not running"
    fi
    [ -f "$OUT/check.ok" ] && ok "check passed" || warn "check not passed yet"
    [ -f "$OUT/baseline_full/DONE" ] && ok "baseline evaluated ($OUT_REL/baseline_full/metrics.md)"
    for arm in $ARMS; do
        d="$OUT/$arm"
        if [ -f "$d/eval/DONE" ]; then ok "$arm: done"
        elif [ -f "$d/train/DONE" ]; then log "$arm: trained, eval-map pending"
        elif [ -f "$d/train/train_log.csv" ]; then
            log "$arm: training, step $(tail -1 "$d/train/train_log.csv" | cut -d, -f1) of $ITERS"
        else log "$arm: not started"; fi
    done
    [ -f "$OUT/run.log" ] && { echo; log "last log lines:"; tail -5 "$OUT/run.log"; }
    [ -f "$OUT/results.md" ] && { echo; cat "$OUT/results.md"; }
    exit 0
fi

# ── background: re-run this script detached, logging to run.log ───────────────
if [ "$BACKGROUND" = true ]; then
    if [ -f "$OUT/run.pid" ] && kill -0 "$(cat "$OUT/run.pid")" 2>/dev/null; then
        err "already running (pid $(cat "$OUT/run.pid")): scripts/map_ablation.sh status"; exit 1
    fi
    args=()
    for a in "${ORIG_ARGS[@]}"; do [ "$a" = --background ] || args+=("$a"); done
    nohup "$0" "${args[@]}" >> "$OUT/run.log" 2>&1 &
    echo $! > "$OUT/run.pid"
    ok "started in the background (pid $!). Progress: scripts/map_ablation.sh status --run $RUN_ID"
    ok "log: $OUT_REL/run.log   (stopping is safe: kill $!, then re-run to resume)"
    exit 0
fi

# ── preflight ─────────────────────────────────────────────────────────────────
command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1 || {
    err "image $SPLAT_IMAGE not found: docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"; exit 1; }
[ -f "$REPO_ROOT/runs/$RUN_ID/manifest.yaml" ] || { err "no run package runs/$RUN_ID"; exit 1; }
[ -f "$REPO_ROOT/$BASE_REL" ] || { err "no base config $BASE_REL"; exit 1; }
if [ "$FORCE" = false ]; then
    free_mb=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
    if [ "$free_mb" -lt "$MIN_FREE_MB" ]; then
        err "only ${free_mb} MB available (want >= ${MIN_FREE_MB} MB): stop the robot stack, or --force"
        exit 1
    fi
fi

RENDER_GID="${RENDER_GID:-}"
if [ -z "$RENDER_GID" ] && [ -f "$REPO_ROOT/docker/.env" ]; then
    RENDER_GID=$(sed -n 's/^RENDER_GID=//p' "$REPO_ROOT/docker/.env" | tail -1)
fi
RENDER_GID="${RENDER_GID:-993}"
# The Jetson's GPU nodes (/dev/nvmap, /dev/nvhost-*) are group `video`; --user drops your
# own groups, so without it CUDA finds the driver but cannot initialize.
VIDEO_GID="${VIDEO_GID:-$(getent group video | cut -d: -f3)}"
VIDEO_GID="${VIDEO_GID:-44}"

in_image() {   # in_image <command...>: in the splat image as you, with the GPU
    docker run --rm --init --runtime nvidia --ipc host \
        --user "$(id -u):$(id -g)" --group-add "$RENDER_GID" --group-add "$VIDEO_GID" \
        -e HOME=/tmp -e MPLBACKEND=Agg \
        -v "$REPO_ROOT:/work" -w /work -e PYTHONPATH="/work/$PKG_REL" \
        "$SPLAT_IMAGE" "$@"
}
gs() { in_image python -m gs_explore "$@"; }

# options every eval-map / map-ablation call gets
EXTRA=()
[ "$LPIPS" = true ] || EXTRA+=(--no-lpips)
if ! in_image python -c "import matplotlib" >/dev/null 2>&1; then
    warn "matplotlib is not in $SPLAT_IMAGE: no figures (numbers only)"
    EXTRA+=(--no-figures)
fi
ARMS_CSV="$(echo $ARMS | tr ' ' ',')"

# ── steps ─────────────────────────────────────────────────────────────────────
step_check() {
    if [ -f "$OUT/check.ok" ]; then ok "check already passed ($OUT_REL/check.log)"; return; fi
    log "check: dependencies, CPU tests, configs, GPU selftest -> $OUT_REL/check.log"
    if ! in_image python -c "import torch; torch.cuda.init(); print(torch.cuda.get_device_name(0))" \
            > "$OUT/gpu.log" 2>&1; then
        err "CUDA does not initialize in $SPLAT_IMAGE as uid $(id -u) with groups $RENDER_GID, $VIDEO_GID:"
        grep -E "Error|ERROR|error" "$OUT/gpu.log" | tail -3
        err "compare as root: docker run --rm --runtime nvidia $SPLAT_IMAGE python -c 'import torch; torch.cuda.init()'"
        err "and the GPU nodes' groups: ls -l /dev/nvmap /dev/nvhost-* /dev/dri/renderD*"
        exit 1
    fi
    ok "GPU: $(tail -1 "$OUT/gpu.log")"
    {
        in_image python -c "import torch, gsplat, scipy, cv2; print('torch', torch.__version__, \
'gsplat', gsplat.__version__, 'cuda', torch.cuda.is_available())" \
        && in_image python -m pytest -q -p no:cacheprovider "$PKG_REL/test/test_map_options.py" \
        && gs map-ablation --base "$BASE_REL" --run "runs/$RUN_ID" --out "$OUT_REL" \
               --iters "$ITERS" --arms "$ARMS_CSV" --configs-only \
        && gs selftest --config "$OUT_REL/configs/flatten.yaml" \
        && { gs selftest --config "$OUT_REL/configs/flatten_prune.yaml" | tee "$OUT/selftest_prune.log"
             grep -q "^passed" "$OUT/selftest_prune.log"; }    # completed = prune ran on the GPU
    } > "$OUT/check.log" 2>&1 || {
        err "check failed; the end of $OUT_REL/check.log:"; tail -25 "$OUT/check.log"; exit 1; }
    touch "$OUT/check.ok"
    ok "check passed"
}

step_baseline() {
    local splat="splats/$RUN_ID"
    if [ -f "$OUT/baseline_full/DONE" ]; then ok "baseline already evaluated"; return; fi
    if [ ! -f "$REPO_ROOT/$splat/point_cloud.ply" ]; then
        warn "no existing splat $splat: skipping the baseline evaluation"; return; fi
    log "baseline: eval-map of $splat (no training)"
    gs eval-map --config "$BASE_REL" --run "runs/$RUN_ID" --splat "$splat" \
        --out "$OUT_REL/baseline_full" --holdout-every 8 "${EXTRA[@]}" \
        || { err "eval-map of $splat failed"; exit 1; }
    ok "baseline: $OUT_REL/baseline_full/metrics.md and figures/"
}

step_run() {
    log "ablation: arms $ARMS, $ITERS iterations each -> $OUT_REL"
    set +e
    gs map-ablation --base "$BASE_REL" --run "runs/$RUN_ID" --out "$OUT_REL" \
        --iters "$ITERS" --arms "$ARMS_CSV" "${EXTRA[@]}"
    rc=$?
    set -e
    case $rc in
        0) ok "all arms done. Table: $OUT_REL/results.md" ;;
        3) warn "a wall-clock limit was hit (checkpoint kept): re-run the same command to continue" ;;
        *) err "an arm failed (exit $rc): see the log above; finished arms are kept" ;;
    esac
    [ -f "$OUT/results.md" ] && cat "$OUT/results.md"
    return $rc
}

step_eval() {
    local dir="${EVAL_DIR%/}"
    dir="${dir#"$REPO_ROOT"/}"
    [ -f "$REPO_ROOT/$dir/point_cloud.ply" ] || { err "no splat at $dir/point_cloud.ply"; exit 1; }
    log "eval-map of $dir -> $dir/eval_map"
    gs eval-map --config "$BASE_REL" --run "runs/$RUN_ID" --splat "$dir" --out "$dir/eval_map" "${EXTRA[@]}"
    ok "$dir/eval_map/metrics.md and figures/"
}

case "$STEP" in
    check)    step_check ;;
    baseline) step_baseline ;;
    run)      step_check; step_run ;;
    all)      step_check; step_baseline; step_run ;;
    eval)     step_eval ;;
esac
rm -f "$OUT/run.pid"
