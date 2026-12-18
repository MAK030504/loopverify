#!/usr/bin/env bash
# Resumable download of a public Google Drive file by id.
# Usage: bash scripts/fetch_gdrive.sh FILE_ID OUT_PATH
# Writes OUT_PATH and OUT_PATH.sha256. Re-running resumes a partial file.
# Drive shows a "can't scan for viruses" notice for large files; the
# drive.usercontent endpoint with confirm=t is Drive's own "Download anyway".
set -euo pipefail
ID="$1"; OUT="$2"
mkdir -p "$(dirname "$OUT")"
URL="https://drive.usercontent.google.com/download?id=${ID}&export=download&confirm=t"
is_html() { [ -f "$1" ] && head -c 200 "$1" | grep -qi "<html"; }
# A quota/error page saved earlier must not be resumed as if it were data.
if is_html "$OUT"; then rm -f "$OUT"; fi
for attempt in 1 2 3 4 5 6 7 8 9 10; do
    if curl -fL --retry 5 --retry-delay 10 -C - -o "$OUT" "$URL"; then
        break
    fi
    if is_html "$OUT"; then break; fi
    echo "attempt $attempt failed; retrying in 30 s" >&2
    sleep 30
done
# Guard against saving an HTML error/quota page instead of the file.
if is_html "$OUT"; then
    echo "ERROR: got an HTML page, not the file (quota or access problem)" >&2
    rm -f "$OUT"
    exit 2
fi
sha256sum "$OUT" | tee "$OUT.sha256"
