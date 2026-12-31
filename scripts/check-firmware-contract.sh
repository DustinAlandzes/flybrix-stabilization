#!/usr/bin/env bash
# Verify generated artifacts and shared constants against a flybrix-firmware checkout.
# Usage: scripts/check-firmware-contract.sh [path-to-flybrix-firmware]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
fw="${1:-$root/../flybrix-firmware}"
[ "$#" -le 1 ] || { echo "usage: $0 [path-to-flybrix-firmware]" >&2; exit 2; }
[ -f "$fw/serial_subcommands.h" ] || { echo "serial_subcommands.h not found in $fw" >&2; exit 1; }
[ -f "$fw/serial_substates.h" ] || { echo "serial_substates.h not found in $fw" >&2; exit 1; }

"$root/scripts/gen-header.sh" --check
"$root/scripts/gen-golden.sh" --check "$fw"

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++14 -Wall -Wextra -Werror -I"$root/include" \
  "$root/tools/contract/check.cpp" -o "$tmp/check"
"$tmp/check" "$fw"
