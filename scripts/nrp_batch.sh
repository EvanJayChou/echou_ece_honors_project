#!/usr/bin/env bash
# nrp_batch.sh — after a run: upload its bag to NRP's S3 and run the batch reconstruction.
#
# Nothing streams into the cluster. Each stage is one Job whose pods pull from S3, work,
# push results back and exit (design: docs/3dgs_design.md §6):
#   1. prep        CPU   bag + GLIM dump -> run package, ICP-aligned to the held-out run
#   2. retrain     GPU   high-quality splat + metrics, one pod per seed (offline.yaml)
#   3. proxy-eval  GPU   view-count proxy vs GauSS-MI on seed 0's splat (onboard config)
# This script waits (locally, with kubectl wait) for each stage before submitting the next.
# Every stage is idempotent: re-running after a failure redoes only what's missing.
#
# Usage:
#   scripts/nrp_batch.sh <bag> --arm ARM --session ID [--heldout RUN] [options]
#
#   <bag>            bags/<name> (directory or .mcap). Its GLIM dump must exist:
#                    bags/<name>_glim/traj_lidar.txt (scripts/splat_from_bag.sh --glim-only <bag>)
#   --arm            frontier | nbv | nbv_proxy | frontier3d | heldout | teleop
#   --session        session id (same room / lighting block)
#   --heldout RUN    the session's held-out run id (required unless --arm heldout)
#   --run-id ID      default: the bag's name
#   --seeds N        retrain seeds (default NRP_NUM_SEEDS)
#   --stages LIST    comma list of prep,retrain,proxy-eval (default: all; heldout: prep)
#   --skip-upload    the bag is already in the store
#   --upload-only    upload and stop (e.g. on the Jetson; submit later with --skip-upload
#                    from any machine with kubectl)
#   --dry-run        render + rule-check manifests only; no upload, nothing on the cluster
#
# Settings: ros2_ws_offboard/deploy/nrp/nrp.env (copy nrp.env.example). Override with NRP_ENV.
# Upload credentials: AWS_ACCESS_KEY_ID / AWS_SECRET_ACCESS_KEY or ~/.aws/credentials.
# Needs kubectl (with an NRP kubeconfig) and python3 + pyyaml; the upload uses python3 +
# boto3 if importable, otherwise the rover-splat Docker image.

_TAG=nrp
source "$(dirname "$0")/common.sh"
trap - EXIT INT TERM   # common.sh's node-cleanup trap; this script starts no ROS nodes
set -euo pipefail

NRP_DIR="$OFFBOARD_WS/deploy/nrp"
NRP_ENV="${NRP_ENV:-$NRP_DIR/nrp.env}"
PKG="$OFFBOARD_WS/src/gs_explore"
SPLAT_IMAGE="${SPLAT_IMAGE:-rover-splat:latest}"

usage() { sed -n '2,31p' "$0" | sed 's/^# \{0,1\}//'; }

BAG="" ARM="" SESSION="" HELDOUT="" RUN_ID="" SEEDS="" STAGES="" SKIP_UPLOAD=false DRY_RUN=false UPLOAD_ONLY=false
while [ $# -gt 0 ]; do
    case "$1" in
        --arm)         ARM="${2:-}"; shift 2 ;;
        --session)     SESSION="${2:-}"; shift 2 ;;
        --heldout)     HELDOUT="${2:-}"; shift 2 ;;
        --run-id)      RUN_ID="${2:-}"; shift 2 ;;
        --seeds)       SEEDS="${2:-}"; shift 2 ;;
        --stages)      STAGES="${2:-}"; shift 2 ;;
        --skip-upload) SKIP_UPLOAD=true; shift ;;
        --upload-only) UPLOAD_ONLY=true; shift ;;
        --dry-run)     DRY_RUN=true; shift ;;
        -h|--help)     usage; exit 0 ;;
        -*)            err "Unknown flag: $1"; usage; exit 1 ;;
        *)             [ -z "$BAG" ] || { err "Only one bag allowed"; exit 1; }; BAG="$1"; shift ;;
    esac
done
[ -n "$BAG" ]     || { err "Missing <bag>"; usage; exit 1; }
[ -n "$ARM" ]     || { err "Missing --arm"; exit 1; }
[ -n "$SESSION" ] || { err "Missing --session"; exit 1; }

# ── Settings ──────────────────────────────────────────────────────────────────
if [ ! -f "$NRP_ENV" ]; then
    err "$NRP_ENV not found. Create it from the template:"
    err "  cp $NRP_DIR/nrp.env.example $NRP_DIR/nrp.env   # then fill in the required values"
    exit 1
fi
set -a
# shellcheck disable=SC1090
source "$NRP_ENV"
set +a
missing=()
for v in NRP_NAMESPACE NRP_IMAGE NRP_STORE NRP_S3_ENDPOINT NRP_S3_SECRET NRP_SCRATCH \
         NRP_GPU_RESOURCE NRP_GPU_PRODUCT NRP_CPU NRP_MEMORY NRP_PREP_CPU NRP_PREP_MEMORY \
         NRP_NUM_SEEDS NRP_JOB_DEADLINE_S NRP_CONFIG NRP_ONBOARD_CONFIG; do
    [ -n "${!v:-}" ] || missing+=("$v")
done
[ ${#missing[@]} -eq 0 ] || { err "Set these in $NRP_ENV: ${missing[*]}"; exit 1; }
[[ "$NRP_IMAGE" == *@sha256:* ]] || warn "NRP_IMAGE is not pinned by digest; benchmark runs should use …@sha256:…"

# ── Run identity ──────────────────────────────────────────────────────────────
BAG_ABS="$(realpath -m "$BAG")"
NAME="$(basename "${BAG_ABS%.mcap}")"
RUN_ID="${RUN_ID:-$NAME}"
SEEDS="${SEEDS:-$NRP_NUM_SEEDS}"
id_re='^[A-Za-z0-9][A-Za-z0-9_.-]*$'
[[ "$RUN_ID" =~ $id_re ]] || { err "Bad run id '$RUN_ID'"; exit 1; }
[[ "$SEEDS" =~ ^[1-9][0-9]*$ ]] || { err "--seeds must be a positive integer"; exit 1; }
if [ "$ARM" = heldout ]; then
    STAGES="${STAGES:-prep}"
    [ -z "$HELDOUT" ] || { err "--heldout makes no sense for --arm heldout"; exit 1; }
else
    STAGES="${STAGES:-prep,retrain,proxy-eval}"
    [ -n "$HELDOUT" ] || { err "Missing --heldout <the session's held-out run id>"; exit 1; }
    [[ "$HELDOUT" =~ $id_re ]] || { err "Bad held-out id '$HELDOUT'"; exit 1; }
fi
for s in ${STAGES//,/ }; do
    case "$s" in prep|retrain|proxy-eval) ;; *) err "Unknown stage '$s'"; exit 1 ;; esac
done

abs() { [[ "$1" = /* ]] && echo "$1" || echo "$REPO_ROOT/$1"; }
CONFIG_PATH="$(abs "$NRP_CONFIG")"
ONBOARD_PATH="$(abs "$NRP_ONBOARD_CONFIG")"
for f in "$CONFIG_PATH" "$ONBOARD_PATH"; do [ -f "$f" ] || { err "Config not found: $f"; exit 1; }; done
OFFLINE_CM="gs-offline-$(sha256sum "$CONFIG_PATH" | cut -c1-12)"
ONBOARD_CM="gs-onboard-$(sha256sum "$ONBOARD_PATH" | cut -c1-12)"

KUBECTL=(kubectl --namespace "$NRP_NAMESPACE")
[ -n "${NRP_KUBE_CONTEXT:-}" ] && KUBECTL+=(--context "$NRP_KUBE_CONTEXT")
python3 -c "import yaml" 2>/dev/null || { err "python3 with pyyaml needed (apt install python3-yaml)"; exit 1; }

log "Run        $RUN_ID  (arm $ARM, session $SESSION${HELDOUT:+, held-out $HELDOUT})"
log "Stages     $STAGES   seeds $SEEDS"
log "Store      $NRP_STORE"
log "Configs    $OFFLINE_CM ($NRP_CONFIG), $ONBOARD_CM ($NRP_ONBOARD_CONFIG)"

# ── Upload (bag + GLIM trajectory) ────────────────────────────────────────────
# gs-explore with boto3: local python3 if it has boto3, else the rover-splat image.
gsx() {
    if python3 -c "import boto3, numpy, yaml" 2>/dev/null; then
        AWS_ENDPOINT_URL="${NRP_S3_PUBLIC_ENDPOINT:-$NRP_S3_ENDPOINT}" PYTHONPATH="$PKG" \
            python3 -m gs_explore "$@"
    elif command -v docker >/dev/null && docker image inspect "$SPLAT_IMAGE" >/dev/null 2>&1; then
        local aws=(); [ -d "$HOME/.aws" ] && aws=(-v "$HOME/.aws:/tmp/.aws:ro" -e AWS_SHARED_CREDENTIALS_FILE=/tmp/.aws/credentials)
        docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$REPO_ROOT:/work" -w /work \
            -e PYTHONPATH="/work/${PKG#"$REPO_ROOT"/}" "${aws[@]}" \
            -e AWS_ACCESS_KEY_ID -e AWS_SECRET_ACCESS_KEY \
            -e AWS_ENDPOINT_URL="${NRP_S3_PUBLIC_ENDPOINT:-$NRP_S3_ENDPOINT}" \
            "$SPLAT_IMAGE" python -m gs_explore "$@"
    else
        err "Uploading needs boto3: pip install boto3 (with numpy, pyyaml), or build $SPLAT_IMAGE"
        return 1
    fi
}

if { [[ ",$STAGES," == *,prep,* ]] || [ "$UPLOAD_ONLY" = true ]; } && [ "$SKIP_UPLOAD" = false ] && [ "$DRY_RUN" = false ]; then
    TRAJ="$(dirname "$BAG_ABS")/${NAME}_glim/traj_lidar.txt"
    [ -e "$BAG_ABS" ] || { err "bag not found: $BAG"; exit 1; }
    [ -f "$TRAJ" ] || { err "No GLIM trajectory at ${TRAJ#"$REPO_ROOT"/}. On the Jetson host: scripts/splat_from_bag.sh --glim-only $BAG"; exit 1; }
    case "$BAG_ABS" in "$REPO_ROOT"/*) ;; *) err "bag must be inside $REPO_ROOT"; exit 1 ;; esac
    log "Uploading bag and GLIM trajectory (skipped if already there)..."
    gsx push "${BAG_ABS#"$REPO_ROOT"/}" --store "$NRP_STORE" --key "bags/$NAME"
    gsx push "${TRAJ#"$REPO_ROOT"/}" --store "$NRP_STORE" --key "bags/${NAME}_glim"
    ok "uploaded"
fi
if [ "$UPLOAD_ONLY" = true ]; then
    ok "Upload done. Submit from a machine with kubectl: scripts/nrp_batch.sh $BAG --arm $ARM --session $SESSION${HELDOUT:+ --heldout $HELDOUT} --skip-upload"
    exit 0
fi
command -v kubectl >/dev/null || { err "kubectl not found (or use --upload-only here and submit elsewhere)"; exit 1; }

# ── Stages ────────────────────────────────────────────────────────────────────
OUT_DIR="$LOG_DIR/nrp"
mkdir -p "$OUT_DIR"

ensure_configmaps() {
    local cm name src key
    for cm in "$OFFLINE_CM:offline.yaml:$CONFIG_PATH" "$ONBOARD_CM:onboard.yaml:$ONBOARD_PATH"; do
        IFS=: read -r name key src <<< "$cm"
        if [ "$DRY_RUN" = true ]; then
            kubectl create configmap "$name" --from-file="$key=$src" --dry-run=client -o name >/dev/null
        else
            "${KUBECTL[@]}" create configmap "$name" --from-file="$key=$src" --dry-run=client -o yaml \
                | "${KUBECTL[@]}" apply -f - >/dev/null
        fi
    done
}

run_stage() {
    local stage="$1" file name
    file="$OUT_DIR/${stage}-${RUN_ID}.yaml"
    python3 "$NRP_DIR/render_job.py" "$stage" --run-id "$RUN_ID" --bag "$NAME" --arm "$ARM" \
        --session "$SESSION" ${HELDOUT:+--heldout "$HELDOUT"} --seeds "$SEEDS" \
        --offline-cm "$OFFLINE_CM" --onboard-cm "$ONBOARD_CM" > "$file" \
        || { err "$stage: manifest rejected (see above)"; exit 1; }
    name="$(python3 -c "import yaml,sys; print(yaml.safe_load(open(sys.argv[1]))['metadata']['name'])" "$file")"
    ok "$stage: rules OK (Job only, 1 h pods, no sleep, 1 GPU max, limits within 20%) -> $file"
    if [ "$DRY_RUN" = true ]; then
        kubectl apply --dry-run=client --validate=false -f "$file" -o name >/dev/null
        return
    fi
    if "${KUBECTL[@]}" get job "$name" >/dev/null 2>&1; then
        err "Job $name already exists. Finished work is skipped on re-run, so delete it and rerun:"
        err "  ${KUBECTL[*]} delete job $name"
        exit 1
    fi
    "${KUBECTL[@]}" apply -f "$file" >/dev/null
    log "$stage: submitted $name; waiting (logs: ${KUBECTL[*]} logs -l job-name=$name --prefix -f)"
    if ! "${KUBECTL[@]}" wait --for=condition=complete "job/$name" --timeout="${NRP_JOB_DEADLINE_S}s"; then
        err "$stage did not complete. Inspect: ${KUBECTL[*]} describe job $name; ${KUBECTL[*]} logs -l job-name=$name --prefix"
        exit 1
    fi
    ok "$stage: complete"
}

ensure_configmaps
for s in prep retrain proxy-eval; do
    [[ ",$STAGES," == *,$s,* ]] && run_stage "$s"
done
if [ "$DRY_RUN" = true ]; then
    ok "Dry run passed. Nothing was uploaded or submitted. Manifests: $OUT_DIR"
else
    ok "Done. Results: $NRP_STORE/results/$RUN_ID/  (seed_<s>/metrics.json, proxy_eval/summary.json)"
fi
