#!/usr/bin/env bash
# Copies the firmware images into the Python package, so that `espdr-rx` and `espdr-tx` find them:
#   S3: what `make -C firmware images` builds (build-rx, build-tx, flash/)
#   C5: what `make -C firmware-c5` (build/) and `make -C firmware-c5 TX=1` (build-tx/) build, as rx-c5.bin and tx-c5.bin
# An image that has not been built is skipped with a note; at least one must be there.
set -euo pipefail
cd "$(dirname "$0")/.."
dst=src/espdr/images
mkdir -p "$dst"
staged=()

stage() {   # stage SOURCE NAME
  if [ -f "$1" ]; then
    cp "$1" "$dst/$2"
    staged+=("$2")
  else
    echo "skipped $2: $1 not built"
  fi
}

stage firmware/build-rx/iq-source.bin rx.bin
stage firmware/build-tx/iq-source.bin tx.bin
stage firmware/flash/bootloader.bin bootloader.bin
stage firmware/flash/partition-table.bin partition-table.bin
stage firmware-c5/build/iq-source.bin rx-c5.bin
stage firmware-c5/build-tx/iq-source.bin tx-c5.bin

[ "${#staged[@]}" -gt 0 ] || { echo "no image built; see docs/install.md" >&2; exit 1; }
if command -v sha256sum >/dev/null; then sum=(sha256sum); else sum=(shasum -a 256); fi   # macOS has only shasum
( cd "$dst" && "${sum[@]}" "${staged[@]}" > SHA256SUMS.txt )
echo "staged in $dst:"; ls -l "$dst"
