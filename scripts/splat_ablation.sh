#!/usr/bin/env bash
# splat_ablation.sh — measure the splat-quality options on one run package, on the Jetson.
#
# Run on the Jetson HOST (it starts containers and tegrastats), with the robot stack
# stopped. Unattended; every finished step is skipped on a re-run.
#
#   scripts/splat_ablation.sh [--run ID] [--iters N] [--holdout-every N] [--arms "a b"]
#   scripts/splat_ablation.sh --final [--run ID]
#
# Default mode (roughly 3-4 h for all arms at 7000 iterations on the Orin Nano):
#   1. configs: one per arm, derived from jetson_hq.yaml (scripts/splat_ablation.py)
#   2. `gs-explore selftest` with each arm's config (GPU check of every option)
#   3. `gs-explore train --iters N` per arm into splats/ablation_<run>/<arm>/,
#      with tegrastats logging system RAM next to it
#   4. splats/ablation_<run>/results.md: PSNR/SSIM raw, colour-corrected, pose-refined
#      and both (the headline), training time, Gaussians, peak GPU/RAM
#   Arms: baseline aa pose exposure 2dgs all_3dgs all_2dgs (see splat_ablation.py).
#
# --final (after editing config/jetson_best.yaml to the ablation's winner):
#   1. the existing full-budget baseline splats/<run>/ re-scored with the same metrics on
#      the same held-out frames (eval-splat; uses ns/<run>/split.json if it matches, else
#      exports one)
#   2. `gs-explore train --config jetson_best.yaml` at its full budget -> splats/<run>_best/
#   3. splats/ablation_<run>/final.md: baseline vs best
#
#   --run            run package under runs/ (default: rover_20261203_184208_hq)
#   --iters          ablation budget (default: 7000)
#   --holdout-every  every N-th keyframe is held out (default: 8, as the baseline)
#   --arms           subset of arms, e.g. "baseline aa"
#   --skip-selftest  skip step 2
#   --force          skip the free-memory check
#
# Override the image with SPLAT_IMAGE.

_TAG=ablation
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM   # common.sh's node-cleanup trap; this script starts no ROS nodes
set -euo pipefail

SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"
PKG_REL=ros2_ws_offboard/src/gs_explore
RUN_ID=rover_20261203_184208_hq
ITERS=7000
HOLDOUT=8
ARMS="baseline aa pose exposure 2dgs all_3dgs all_2dgs"
FINAL=false SELFTEST=true FORCE=false
MIN_FREE_MB=5000

usage() { sed -n '2,35p' "$0" | sed 's/^# \{0,1\}//'; }

while [ $# -gt 0 ]; do
    case "$1" in
        --run)           RUN_ID="${2:-}"; shift 2 ;;
        --iters)         ITERS="${2:-}"; shift 2 ;;
        --holdout-every) HOLDOUT="${2:-}"; shift 2 ;;
        --arms)          ARMS="${2:-}"; shift 2 ;;
        --final)         FINAL=true; shift ;;
        --skip-selftest) SELFTEST=false; shift ;;
        --force)         FORCE=true; shift ;;
        -h|--help)       usage; exit 0 ;;
        *)               err "Unknown argument: $1"; usage; exit 1 ;;
    esac
done

command -v docker >/dev/null || { err "docker not found: run this on the Jetson host, not inside a container"; exit 1; }
docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1 || {
    err "image $SPLAT_IMAGE not found: docker build -f docker/Dockerfile.splat -t $SPLAT_IMAGE docker/"; exit 1; }
[ -f "$REPO_ROOT/runs/$RUN_ID/manifest.yaml" ] || { err "no run package runs/$RUN_ID"; exit 1; }
if [ "$FORCE" = false ]; then
    free_mb=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
    if [ "$free_mb" -lt "$MIN_FREE_MB" ]; then
        err "only ${free_mb} MB available (want >= ${MIN_FREE_MB} MB): stop the robot stack, or --force"
        exit 1
    fi
fi
HAVE_TEGRASTATS=false
command -v tegrastats >/dev/null && HAVE_TEGRASTATS=true
[ "$HAVE_TEGRASTATS" = true ] || warn "tegrastats not found: no system RAM numbers"

RENDER_GID="${RENDER_GID:-}"
if [ -z "$RENDER_GID" ] && [ -f "$REPO_ROOT/docker/.env" ]; then
    RENDER_GID=$(sed -n 's/^RENDER_GID=//p' "$REPO_ROOT/docker/.env" | tail -1)
fi
RENDER_GID="${RENDER_GID:-993}"

in_image() {   # in_image <command...>: in the splat image as you, with the GPU
    docker run --rm --init --runtime nvidia --ipc host \
        --user "$(id -u):$(id -g)" --group-add "$RENDER_GID" -e HOME=/tmp \
        -v "$REPO_ROOT:/work" -w /work -e PYTHONPATH="/work/$PKG_REL" \
        "$SPLAT_IMAGE" "$@"
}
gs() { in_image python -m gs_explore "$@"; }

# with_tegrastats <dir> <command...>: run the command while tegrastats logs to <dir>
with_tegrastats() {
    local dir="$1"; shift
    local pid=""
    mkdir -p "$dir"
    if [ "$HAVE_TEGRASTATS" = true ]; then
        tegrastats --interval 1000 > "$dir/tegrastats.log" 2>/dev/null &
        pid=$!
    fi
    set +e
    "$@"
    local rc=$?
    set -e
    [ -n "$pid" ] && kill "$pid" 2>/dev/null || true
    return $rc
}

ROOT_REL="splats/ablation_$RUN_ID"
CFG_REL="$ROOT_REL/configs"
mkdir -p "$REPO_ROOT/$CFG_REL"
log "configs from $PKG_REL/config/jetson_hq.yaml (iters $ITERS) -> $CFG_REL"
in_image python scripts/splat_ablation.py configs --base "$PKG_REL/config/jetson_hq.yaml" \
    --out "$CFG_REL" --iters "$ITERS" >/dev/null

if [ "$FINAL" = true ]; then
    # 1. the existing full-budget baseline, re-scored on the same held-out frames
    BASE_SPLAT="splats/$RUN_ID"
    [ -f "$REPO_ROOT/$BASE_SPLAT/point_cloud.ply" ] || { err "no baseline splat $BASE_SPLAT"; exit 1; }
    DATASET="ns/$RUN_ID"
    # reuse ns/<run> (e.g. the splatfacto export) only if it has the same split
    if ! python3 -c 'import json, sys
s = json.load(open(sys.argv[1]))
sys.exit(0 if (s["run_id"], s["holdout_every"], s["image_downscale"]) == (sys.argv[2], int(sys.argv[3]), 2) else 1)' \
            "$REPO_ROOT/$DATASET/split.json" "$RUN_ID" "$HOLDOUT" 2>/dev/null; then
        DATASET="$ROOT_REL/ns_$RUN_ID"
        [ -f "$REPO_ROOT/$DATASET/split.json" ] || gs export-ns --config "$PKG_REL/config/jetson_hq.yaml" \
            --run "runs/$RUN_ID" --out "$DATASET" --holdout-every "$HOLDOUT"
    fi
    if [ ! -f "$REPO_ROOT/$ROOT_REL/baseline_full/metrics.json" ]; then
        log "re-scoring $BASE_SPLAT on $DATASET's held-out frames"
        gs eval-splat --config "$CFG_REL/eval_full.yaml" --run "runs/$RUN_ID" --dataset "$DATASET" \
            --splat "$BASE_SPLAT/point_cloud.ply" --out "$ROOT_REL/baseline_full"
    fi
    # 2. jetson_best.yaml at its full budget (resumable)
    BEST_REL="splats/${RUN_ID%_hq}_best"
    log "training $PKG_REL/config/jetson_best.yaml -> $BEST_REL"
    gs selftest --config "$PKG_REL/config/jetson_best.yaml" | tee "$REPO_ROOT/$ROOT_REL/selftest_best.log" \
        || warn "selftest with jetson_best.yaml did not pass (see $ROOT_REL/selftest_best.log)"
    with_tegrastats "$REPO_ROOT/$BEST_REL" gs train --config "$PKG_REL/config/jetson_best.yaml" \
        --run "runs/$RUN_ID" --out "$BEST_REL" --holdout-every "$HOLDOUT" \
        || { err "training jetson_best failed or hit its time limit (re-run to resume)"; exit 1; }
    in_image python scripts/splat_ablation.py table "baseline (30k)=$ROOT_REL/baseline_full" \
        "jetson_best=$BEST_REL" --out "$ROOT_REL/final.md" \
        --title "# jetson_best.yaml vs jetson_hq.yaml on runs/$RUN_ID (full budget, same held-out frames)"
    ok "table: $ROOT_REL/final.md   splat: $BEST_REL/point_cloud.ply"
    exit 0
fi

# 2. selftests
if [ "$SELFTEST" = true ]; then
    for arm in $ARMS; do
        f="$REPO_ROOT/$ROOT_REL/selftest_$arm.log"
        [ -s "$f" ] && grep -q '^passed *True' "$f" && continue
        log "selftest: $arm"
        gs selftest --config "$CFG_REL/$arm.yaml" > "$f" 2>&1 \
            && ok "selftest $arm passed" || warn "selftest $arm FAILED (see ${f#"$REPO_ROOT"/})"
    done
fi

# 3. arms
entries=()
for arm in $ARMS; do
    out="$ROOT_REL/$arm"
    entries+=("$arm=$out")
    if [ -f "$REPO_ROOT/$out/DONE" ]; then
        ok "$arm already done"
        continue
    fi
    log "train: $arm ($ITERS iterations) -> $out"
    if with_tegrastats "$REPO_ROOT/$out" gs train --config "$CFG_REL/$arm.yaml" --run "runs/$RUN_ID" \
            --out "$out" --iters "$ITERS" --holdout-every "$HOLDOUT" > "$REPO_ROOT/$out.log" 2>&1; then
        ok "$arm done"
    else
        warn "$arm failed (see $out.log); continuing"
    fi
done

# 4. table
in_image python scripts/splat_ablation.py table "${entries[@]}" --out "$ROOT_REL/results.md" \
    --title "# Splat-quality ablation on runs/$RUN_ID ($ITERS iterations, every ${HOLDOUT}th keyframe held out)"
ok "table: $ROOT_REL/results.md   renders: $ROOT_REL/<arm>/renders/   view: scripts/view_splat.sh $ROOT_REL/<arm>"
