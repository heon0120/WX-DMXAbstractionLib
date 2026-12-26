#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
set -eu
root="$(CDPATH= cd "$(dirname "$0")/.." && pwd)"
build="$(mktemp -d)"
trap 'rm -rf "$build"' EXIT
cmake -S "$root" -B "$build" -DBUILD_TESTING=ON -DCMAKE_C_FLAGS="-O1 -g -fsanitize=thread"
cmake --build "$build" --target dmx_core_test
(cd "$build" && ctest -R "^core$" --output-on-failure)
