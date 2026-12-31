#!/usr/bin/env bash
# Host-side check of the C ABI: build the staticlib natively, compile tools/ffi-smoke/smoke.cpp against the
# generated header, link and run. Needs g++. (Does not prove the ARM link; see docs/FIRMWARE_INTEGRATION.md.)
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
cargo build -p flybrix-core
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
g++ -std=c++14 -Wall -Wextra -Iinclude tools/ffi-smoke/smoke.cpp target/debug/libflybrix_core.a -lpthread -ldl -lm -o "$tmp/smoke"
"$tmp/smoke"
