#!/usr/bin/env bash
# Regenerate crates/flybrix-proto/tests/golden_vectors.txt from the firmware's own cobs.h/cobs.cpp.
# Usage: scripts/gen-golden.sh [path-to-flybrix-firmware]   (default: ../flybrix-firmware)
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
fw="${1:-$root/../flybrix-firmware}"
[ -f "$fw/cobs.cpp" ] || { echo "cobs.cpp not found in $fw" >&2; exit 1; }
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++14 -I"$fw" "$root/tools/golden/gen_golden.cpp" "$fw/cobs.cpp" -o "$tmp/gen_golden"
"$tmp/gen_golden" | tee "$tmp/out.txt" | grep '^#' || true
grep -v '^#' "$tmp/out.txt" > "$root/crates/flybrix-proto/tests/golden_vectors.txt"
echo "wrote crates/flybrix-proto/tests/golden_vectors.txt ($(wc -l < "$root/crates/flybrix-proto/tests/golden_vectors.txt") vectors)"
