#!/usr/bin/env bash
# Regenerate crates/flybrix-proto/tests/golden_vectors.txt from the firmware's own cobs.h/cobs.cpp.
# Usage: scripts/gen-golden.sh [--check] [path-to-flybrix-firmware]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
check=0
if [ "${1:-}" = "--check" ]; then
  check=1
  shift
fi
fw="${1:-$root/../flybrix-firmware}"
[ "$#" -le 1 ] || { echo "usage: $0 [--check] [path-to-flybrix-firmware]" >&2; exit 2; }
[ -f "$fw/cobs.cpp" ] || { echo "cobs.cpp not found in $fw" >&2; exit 1; }
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++14 -I"$fw" "$root/tools/golden/gen_golden.cpp" "$fw/cobs.cpp" -o "$tmp/gen_golden"
"$tmp/gen_golden" > "$tmp/raw.txt"
grep '^#' "$tmp/raw.txt" || true
grep -v '^#' "$tmp/raw.txt" > "$tmp/vectors.txt"
out="$root/crates/flybrix-proto/tests/golden_vectors.txt"
if [ "$check" -eq 1 ]; then
  diff -u "$out" "$tmp/vectors.txt"
  echo "crates/flybrix-proto/tests/golden_vectors.txt is up to date"
else
  cp "$tmp/vectors.txt" "$out"
  echo "wrote crates/flybrix-proto/tests/golden_vectors.txt ($(wc -l < "$out") vectors)"
fi
