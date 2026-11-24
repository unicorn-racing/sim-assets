#!/usr/bin/env bash
# Build the release archive of the committed assets:
#   ./make_archive.sh [out_dir]  ->  out_dir/sim-assets-<VERSION>.tar.zst  +  .sha256
# The archive holds the files of HEAD (git archive, so it is reproducible from a commit), with MANIFEST.sha256 at the top.
set -euo pipefail
cd "$(dirname "$0")"
VER=$(cat VERSION)
OUT=$(realpath -m "${1:-dist}")
mkdir -p "$OUT"
[ -z "$(git status --porcelain)" ] || { echo "commit first (working tree not clean)"; exit 1; }
NAME=sim-assets-$VER.tar.zst
git archive --format=tar HEAD car hall_v2 tools MANIFEST.sha256 VERSION README.md LICENSE NOTICE.md PROVENANCE.md | zstd -19 -T0 -q -o "$OUT/$NAME" -f
(cd "$OUT" && sha256sum "$NAME" > "$NAME.sha256")
ls -l "$OUT/$NAME"; cat "$OUT/$NAME.sha256"
