#!/usr/bin/env sh
# Build the portable Guardian core, the host runtime and the unit tests with the
# host C++ compiler (no QNX SDK needed). Works with g++ (MinGW, Linux) and clang++.
# Usage: scripts/build_host.sh [compiler]
set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CXX="${1:-${CXX:-g++}}"
OUT="$ROOT/build"
mkdir -p "$OUT"
FLAGS="-std=c++14 -O2 -Wall -Wextra -Wno-unused-parameter -I$ROOT/qnx/include"
CORE="types config protocol validator envelope estimator governor state_machine monitor guardian platform runtime_common"
SRCS=""
for f in $CORE; do SRCS="$SRCS $ROOT/qnx/src/$f.cpp"; done

LIBS=""
EXE=""
case "$(uname -s 2>/dev/null)" in
  MINGW*|MSYS*|CYGWIN*) LIBS="-lws2_32"; EXE=".exe"; FLAGS="$FLAGS -D__USE_MINGW_ANSI_STDIO=1" ;;
esac

echo "compiler: $($CXX --version | head -1)"
$CXX $FLAGS $SRCS "$ROOT/qnx/src/main_host.cpp" -o "$OUT/gg_guardian_host$EXE" $LIBS
$CXX $FLAGS $SRCS "$ROOT/qnx/tests/test_main.cpp" -o "$OUT/gg_tests$EXE" $LIBS
echo "built $OUT/gg_guardian_host$EXE and $OUT/gg_tests$EXE"
