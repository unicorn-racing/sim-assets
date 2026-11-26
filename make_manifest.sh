#!/usr/bin/env bash
# MANIFEST.sha256: sha256 of every asset file (fetch_assets.sh and racing-sim check verify it after unpacking).
set -euo pipefail
cd "$(dirname "$0")"
find car hall_v2 room_i104 -type f | LC_ALL=C sort | xargs sha256sum > MANIFEST.sha256
wc -l MANIFEST.sha256
