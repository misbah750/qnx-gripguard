#!/bin/bash
# Build GripGuard for QNX, copy it to a running QNX target (for example the QEMU VM), run the unit
# tests there, then run the closed-loop evaluation against the QNX runtime, with and without CPU load.
# Run it on the Linux machine (or WSL2 Ubuntu) that has QNX SDP 8.0 and can reach the target by SSH.
#
#   bash scripts/qnx_eval.sh root@192.168.122.223            # everything, results in results_qnx/
#   OUT=results_qnx2 PORT=45710 bash scripts/qnx_eval.sh root@192.168.122.223
#
# Environment: OUT (results folder, default results_qnx), REMOTE_DIR (default /tmp/gg),
# PORT (Guardian UDP port, default 45700), PYTHON (default ~/venv/bin/python or python3),
# QNX_SDP (default ~/qnx800), LOAD_TEST (1 = also run the real-time scenario under CPU load).
set -euo pipefail
TARGET=${1:?usage: bash scripts/qnx_eval.sh USER@HOST}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${OUT:-results_qnx}
case "$OUT" in /*) ;; *) OUT="$ROOT/$OUT" ;; esac
REMOTE_DIR=${REMOTE_DIR:-/tmp/gg}
PORT=${PORT:-45700}
LOAD_TEST=${LOAD_TEST:-1}
if [ -z "${PYTHON:-}" ]; then
    if [ -x "$HOME/venv/bin/python" ]; then PYTHON="$HOME/venv/bin/python"; else PYTHON=python3; fi
fi
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=8)
mkdir -p "$OUT"

echo "== 1. build for QNX x86_64 with the QNX SDP"
# shellcheck disable=SC1091
source "${QNX_SDP:-$HOME/qnx800}/qnxsdp-env.sh" >/dev/null
make -C "$ROOT/qnx"

echo "== 2. copy to $TARGET:$REMOTE_DIR"
ssh "${SSH_OPTS[@]}" "$TARGET" "mkdir -p $REMOTE_DIR"
scp -q "${SSH_OPTS[@]}" "$ROOT/qnx/build-x86_64/gripguard" "$ROOT/qnx/build-x86_64/gg_tests" \
    "$ROOT/qnx/config/gripguard.conf" "$ROOT/test_vectors/protocol_vectors.txt" "$TARGET:$REMOTE_DIR/"

echo "== 3. unit tests on the target"
ssh "${SSH_OPTS[@]}" "$TARGET" "uname -a; pidin info | head -4; cd $REMOTE_DIR && ./gg_tests protocol_vectors.txt" \
    | tee "$OUT/qnx_target_unit_tests.txt" | tail -1

echo "== 4. closed-loop evaluation against the QNX runtime (all scenarios and modes)"
cd "$ROOT/host"
"$PYTHON" -m evaluator.run_all --ssh "$TARGET" --remote-dir "$REMOTE_DIR" --port "$PORT" --out "$OUT"

if [ "$LOAD_TEST" = 1 ]; then
    echo "== 5. real-time scenario while two busy loops at priority 10 (normal apps) load both CPUs"
    # Each loop stops by itself after 35 s, so nothing is left running on the target.
    ssh "${SSH_OPTS[@]}" "$TARGET" \
        'for i in 1 2; do on -p 10 sh -c "while [ \$SECONDS -lt 35 ]; do :; done" </dev/null >/dev/null 2>&1 & done'
    "$PYTHON" -m evaluator.run_all --ssh "$TARGET" --remote-dir "$REMOTE_DIR" --port "$PORT" \
        --scenarios link_dropout --modes gripguard --out "$OUT/cpu_load" --no-plots
fi
echo "== done: $OUT"
