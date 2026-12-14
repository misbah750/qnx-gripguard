# Test plan and status

Status key:
- **PASS** - run on the development PC (Windows 11, MinGW g++ 6.3, Python 3.12) and passing.
- **PASS (QNX)** - run on QNX 8.0.0 in a QEMU x86_64 VM (QNX SDP 8.0, gcc 12.2.0) and passing; see section 4.
- **NOT RUN** - written but not yet executed. Planned work.

## 1. Guardian unit tests (C++), PASS: 39 tests, 373 checks

Run: `sh scripts/build_host.sh && ./build/gg_tests test_vectors/protocol_vectors.txt`, or on Windows PowerShell `powershell -ExecutionPolicy Bypass -File scripts\build_host.ps1` (builds and runs the tests)

| Area | Tests | SRS |
|---|---|---|
| Protocol | CRC-32 known vector; packet sizes 204 / 100; input and output round trips; rejection of truncation, bad magic, version, type, payload length and CRC; 32-bit sequence wrap; **cross-language vectors** shared with Python | Section 6 (interfaces) |
| Validator | sequence order and gaps, simulation-time gap → stale; ground-truth field rejected outside oracle mode; NaN/Inf/out-of-range telemetry | |
| Envelope | A = η·μ·g, demand ratio, residual capacity, invalid parameters | |
| Governor | approve inside the envelope; constrain combined demand; lateral-saturation priority; **20 000-case random property test**: no output exceeds the envelope, whatever the input, state, previous command or measured lateral load; look-ahead brakes before a curve; measured lateral load in the residual; drive traction fraction; REJECT output; grip-aware minimum-risk deceleration; invalid model parameters never approve | GG-FR-047 to 052 |
| Estimator | prior and context (lower only); proven bound and decay after a ramped unwind; wheel-slip ceiling held while easing off; sudden grip drop not optimistic; yaw-residual slip; lag-aware shortfall (no false slip from actuator lag); multiplicative relaxation; low-confidence fallback; oracle mode | GG-FR-043 to 046 |
| State machine | every transition, priority order, invalid data and fault latching | Section 8 |
| Actuation monitor, metrics | mismatch detection with lag model; percentile maths | GG-FR-053 |
| Infrastructure | 64-bit formatting without `%llu`; bounded SPSC ring (overflow counted); config file loading (unknown key, out of range, bad syntax all refused) | GG-FR-038 |
| Guardian end-to-end | dry cruise with a vehicle that follows the authorized command; stale input → DEGRADED → MINIMUM_RISK; **replaying the same inputs gives byte-identical outputs** | GG-FR-054 |

## 2. Host tests (Python), PASS: 18 test cases

Run: `cd host && python -m pytest -q tests`

| File | What it checks |
|---|---|
| `test_protocol.py` | sizes match the SRS; CRC is CRC-32/IEEE; round trips; corruption rejected; the shared vector file matches the Python encoder |
| `test_sim.py` | track heading and curvature; friction zones; dry cornering matches kinematics at low lateral g; lateral acceleration and braking on ice bounded by friction; planner speed profile; preview horizon covers the low-grip stopping distance |
| `test_closed_loop.py` | starts the real C++ host Guardian: GripGuard keeps control on ice where the unguarded planner does not; the dry road costs little time; the ground-truth field is rejected outside oracle mode |

## 3. Closed-loop evaluation, PASS (light simulator)

Run: `cd host && python -m evaluator.run_all --out ../results` (about 3 minutes).

The run covers 7 scenarios × 6 modes. The modes are: none, fixed_dry, fixed_ice, gripguard, gripguard_nowheel and oracle. The `oracle` and `fixed_*` baselines reuse the same Guardian through the evaluation-only oracle field, so the comparison changes only the grip value.

Outputs written to `results/`:
- `summary.md` / `.csv` / `.json`;
- a trace and decision log per run;
- one figure per scenario.

The results table is in the README.

Loss of control (LOC) means a lane departure greater than 3.5 m or a sideslip greater than 20°. A run is recorded as a crash at 6.5 m or 1.2 rad.

## 4. On QNX 8.0 (QEMU x86_64 VM), PASS (QNX)

Run: `bash scripts/qnx_eval.sh root@<vm-ip>` (setup: `docs/qnx-qemu-wsl2.md`). Output: `results_qnx/`.

| Test | Result | SRS / proposal |
|---|---|---|
| Build `main_qnx.cpp` and the core with the QNX SDP 8.0 toolchain (`qnx/Makefile`, `q++ -Vgcc_ntox86_64`) | Builds with `-Wall -Wextra`, no warnings | Proposal §10 |
| Unit tests on QNX (`gg_tests`) | 39 tests, 373 checks, 0 failures (`results_qnx/qnx_target_unit_tests.txt`) | all |
| Closed loop: every scenario and mode with the Guardian on QNX (lockstep, plus real-time G) | 31 Guardian runs; outcomes, distances and times identical to the PC run | §10.2 |
| Real time at 50 Hz (scenario G), idle VM | 0 missed deadlines, timer 18.6–21.4 ms, decision time p99 ≤ 30 µs | 5 ms p99 target |
| Real time with two priority-10 busy loops on both vCPUs | Same outcome and state sequence; p99 ≤ 70 µs; 6 missed deadlines (timer up to 30.4 ms; see limitations) | Proposal §10.5 |
| Sender stops (end of each real-time run, and the 0.4 s dropout): the Guardian reaches MINIMUM_RISK on its timer alone | DEGRADED, then MINIMUM_RISK 20 ms later, both timer-triggered (`trigger` = 1 in the decision log), with and without load | GG-FR-054 |

## 5. Not run yet (needs hardware, a kernel trace or CARLA)

| Test | Needs | SRS / proposal |
|---|---|---|
| Build for `aarch64le` and repeat section 4 on a Raspberry Pi 4/5 | Pi with the QNX Quick Start Target Image | Proposal §10 |
| 10-minute run at 50 Hz with `safety_runmask = 0x2` and CPU load | QNX target, ideally hardware | 5 ms p99 target |
| Kernel trace (`tracelogger`, System Profiler) showing the safety thread pre-empting the logger, and explaining the missed deadlines in the VM | QNX target + Momentics | Proposal §10.5 |
| CARLA closed loop: frame conversions, `tire_friction` → μ calibration, four-way comparison | CARLA 0.9.15, GPU with ≥ 8 GB (CARLA's recommendation) | SRS §6.3, §10.3 |
| Parameter sweeps (η, persistence, relaxation distance) on held-out scenarios | either simulator | Proposal §14 |
