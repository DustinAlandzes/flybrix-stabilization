#!/usr/bin/env bash
# Regenerate include/flybrix_core.h with cbindgen.
#   scripts/gen-header.sh           rewrite the header
#   scripts/gen-header.sh --check   fail if the committed header is stale (use in CI)
# Install cbindgen once with:  cargo install cbindgen --locked --version 0.29.2
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
command -v cbindgen >/dev/null || { echo "cbindgen not found; run: cargo install cbindgen --locked --version 0.29.2" >&2; exit 1; }
if [ "${1:-}" = "--check" ]; then
  tmp="$(mktemp)"
  trap 'rm -f "$tmp"' EXIT
  cbindgen --config cbindgen.toml --crate flybrix-core --output "$tmp" 2>/dev/null
  diff -u include/flybrix_core.h "$tmp" && echo "include/flybrix_core.h is up to date"
else
  cbindgen --config cbindgen.toml --crate flybrix-core --output include/flybrix_core.h
  echo "wrote include/flybrix_core.h"
fi
