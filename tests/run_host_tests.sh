#!/usr/bin/env bash
# Camerastream host tests (verification layer 1: host / mock only)
set -euo pipefail
cd "$(dirname "$0")/.."
CXX="${CXX:-g++}"
CXXFLAGS="-std=c++11 -Wall -Wextra -Werror -O1"
if [ "${CAMERASTREAM_SANITIZE:-0}" = "1" ]; then
  CXXFLAGS="$CXXFLAGS -fsanitize=address,undefined -fno-sanitize-recover=all"
fi
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
"$CXX" $CXXFLAGS tests/host_test.cpp -o "$OUT/host_test"
"$OUT/host_test"
"$CXX" $CXXFLAGS -Itests/mock_esp32 tests/adapter_syntax_test.cpp -o "$OUT/adapter_syntax_test"
"$OUT/adapter_syntax_test"
