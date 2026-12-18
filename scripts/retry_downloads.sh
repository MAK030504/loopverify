#!/usr/bin/env bash
# Retry the Google Drive downloads that hit "Quota exceeded" (LOG.md M1.4).
# Ordinary full downloads, retried every RETRY_H hours, one file at a time,
# for at most MAX_H hours. Usage: [ONLY=<substring>] bash scripts/retry_downloads.sh
# ONLY: download only the files whose output path contains this text (e.g. escalator).
set -uo pipefail
cd "$(dirname "$0")/.."
START_DELAY_H="${START_DELAY_H:-0}"
RETRY_H="${RETRY_H:-3}"
MAX_H="${MAX_H:-48}"
LOGF=data/download_retry.log
mkdir -p data
log() { echo "$(date '+%F %T') $*" | tee -a "$LOGF"; }

FILES=(
  "1i9F8a4AuVHpb0qMegxSl0cVmTYXF_DBT data/cse/raw/static_warehouse_robot1.bag"
  "1a9s7fTWa9hOu-dwKWlH57vC1ZC0tbl5v data/fusionportable/raw/20220216_escalator_day.bag.7z"
)
sleep $((START_DELAY_H * 3600))
deadline=$(( $(date +%s) + MAX_H * 3600 ))
for entry in "${FILES[@]}"; do
  id="${entry%% *}"; out="${entry#* }"
  if [ -n "${ONLY:-}" ] && [[ "$out" != *"$ONLY"* ]]; then continue; fi
  while :; do
    log "try $out"
    if bash scripts/fetch_gdrive.sh "$id" "$out" >> "$LOGF" 2>&1; then
      log "OK $out"; break
    fi
    if [ "$(date +%s)" -ge "$deadline" ]; then log "GAVE UP $out after ${MAX_H} h"; exit 1; fi
    log "not available (quota?), next try in ${RETRY_H} h"
    sleep $((RETRY_H * 3600))
  done
done
log "all downloads done"
