#!/bin/bash
# Paced, on-camera demo of GripGuard running on QNX 8.0, for screen-recording the hackathon video
# (about 75 seconds). Run it in WSL2 Ubuntu (or the Linux host) with the QNX VM up, after
# scripts/qnx_eval.sh has run once (that copies gripguard, gg_tests and the config to the VM).
#
#   bash scripts/qnx_demo.sh root@192.168.122.223
#
# Environment: REMOTE_DIR (default /tmp/gg), PORT (default 45700), PAUSE (seconds between steps, default 2),
# PYTHON (default ~/venv/bin/python or python3).
set -euo pipefail
TARGET=${1:?usage: bash scripts/qnx_demo.sh USER@HOST}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
REMOTE_DIR=${REMOTE_DIR:-/tmp/gg}
PORT=${PORT:-45700}
PAUSE=${PAUSE:-2}
if [ -z "${PYTHON:-}" ]; then
    if [ -x "$HOME/venv/bin/python" ]; then PYTHON="$HOME/venv/bin/python"; else PYTHON=python3; fi
fi
OUT=$(mktemp -d)
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=8 "$TARGET")
B=$'\e[1;36m'; D=$'\e[2m'; N=$'\e[0m'

step() { echo; echo "${B}== $*${N}"; sleep "$PAUSE"; }
show() { echo "${D}\$ $*${N}"; sleep 1; }

clear 2>/dev/null || true
echo "${B}QNX GripGuard: a grip-aware safety Guardian, running on QNX 8.0${N}"
echo "The car and road are simulated on this laptop; the Guardian runs on QNX in a virtual machine."
sleep "$PAUSE"

step "1. QNX 8.0, running in a QEMU virtual machine on this laptop"
show "ssh $TARGET uname -a; pidin info"
"${SSH[@]}" "uname -a; pidin info | head -2"

step "2. GripGuard is built with the QNX SDP 8.0 toolchain (q++, gcc 12.2.0)"
show "file qnx/build-x86_64/gripguard"
(cd "$ROOT" && file qnx/build-x86_64/gripguard) | sed 's/, BuildID.*//'

step "3. Its unit tests, running on QNX"
show "ssh $TARGET $REMOTE_DIR/gg_tests protocol_vectors.txt"
"${SSH[@]}" "cd $REMOTE_DIR && ./gg_tests protocol_vectors.txt | tail -3"

step "4. Wet curve, same planner: no guard, then GripGuard on QNX"
cd "$ROOT/host"
show "run_all --ssh $TARGET --scenarios wet_curve --modes none gripguard"
"$PYTHON" -m evaluator.run_all --ssh "$TARGET" --remote-dir "$REMOTE_DIR" --port "$PORT" \
    --scenarios wet_curve --modes none gripguard --no-plots --out "$OUT/wet" | grep wet_curve

step "5. Real time at 50 Hz, with a 0.4 s telemetry dropout. Meanwhile, the Guardian's threads on QNX:"
"$PYTHON" -m evaluator.run_all --ssh "$TARGET" --remote-dir "$REMOTE_DIR" --port "$PORT" \
    --scenarios link_dropout --no-plots --out "$OUT/rt" > "$OUT/rt.log" 2>&1 &
sim=$!
sleep 5
show "ssh $TARGET pidin -p gripguard        # priorities: 30 safety, 25 receive, 8 logger (f = FIFO)"
"${SSH[@]}" "pidin -p gripguard" | grep -E "pid tid|${REMOTE_DIR#/}/gripguard" || true
echo "${D}(the run takes about 26 s in real time)${N}"
wait "$sim"
grep link_dropout "$OUT/rt.log"

step "6. What the Guardian logged on QNX: each state change and what triggered it"
"$PYTHON" - "$OUT/rt/link_dropout__gripguard__decisions.csv" <<'EOF'
import csv, sys
rows = [r for r in csv.reader(open(sys.argv[1])) if r and not r[0].startswith("#")]
hdr, rows = rows[0], rows[1:]
ti, si, tr = hdr.index("mono_ns"), hdr.index("state"), hdr.index("trigger")
t0, prev = int(rows[0][ti]), None
for r in rows:
    if r[si] != prev:
        why = "its own 20 ms timer (no packets)" if r[tr] == "1" else "a packet from the simulator"
        print(f"  t = {(int(r[ti]) - t0) / 1e9:6.2f} s   {r[si]:13s} triggered by {why}")
        prev = r[si]
EOF

step "7. The Guardian's own timing report (decision time and the 20 ms timer)"
cat "$OUT/rt/link_dropout__gripguard__guardian.txt"
echo
echo "${B}Done. Full results: results_qnx/ (scripts/qnx_eval.sh)${N}"
rm -rf "$OUT"
