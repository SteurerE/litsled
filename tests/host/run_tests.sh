#!/usr/bin/env bash
# Compile and run the host-side C++ unit tests for the hardware-independent
# firmware logic (no PlatformIO, no AVR toolchain, no Rosetta required).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"
CXX="${CXX:-clang++}"

mkdir -p "$BUILD_DIR"

"$CXX" -std=c++17 -O2 -Wall -Wextra \
    -I "$REPO_ROOT/src" -I "$SCRIPT_DIR" \
    -DFIXTURE_DIR="\"$REPO_ROOT/tests/fixtures\"" \
    "$SCRIPT_DIR"/*.cpp \
    -o "$BUILD_DIR/host_tests"

"$BUILD_DIR/host_tests" "$@"
